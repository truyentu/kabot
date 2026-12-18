#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <algorithm>
#include <cmath>

namespace robotcontroller::planning {
namespace {
using robotcore::kinematics::JointKind;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
double CleanZ(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool Fin3(const std::array<double, 3>& p, double cap = 1.0e6) noexcept {
    return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]) && std::hypot(p[0], std::hypot(p[1], p[2])) <= cap;
}
struct R34 { double r[9]{1, 0, 0, 0, 1, 0, 0, 0, 1}, p[3]{0, 0, 0}; };
R34 Mul34(const R34& a, const R34& b) noexcept {
    R34 c{};
    for (int i = 0; i < 3; ++i) {
        const double a0 = a.r[3 * i], a1 = a.r[3 * i + 1], a2 = a.r[3 * i + 2];
        c.r[3 * i] = a0 * b.r[0] + a1 * b.r[3] + a2 * b.r[6];
        c.r[3 * i + 1] = a0 * b.r[1] + a1 * b.r[4] + a2 * b.r[7];
        c.r[3 * i + 2] = a0 * b.r[2] + a1 * b.r[5] + a2 * b.r[8];
        c.p[i] = a0 * b.p[0] + a1 * b.p[1] + a2 * b.p[2] + a.p[i];
    }
    return c;
}
R34 Rpy34(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) noexcept {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return {{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr}, {xyz[0], xyz[1], xyz[2]}};
}
R34 AxisRot34(const R34& pre, const std::array<double, 3>& u, double th) noexcept {
    const double c = std::cos(th), s = std::sin(th), om = 1.0 - c, x = u[0], y = u[1], z = u[2];
    return Mul34(pre, {{c + x * x * om, x * y * om - z * s, x * z * om + y * s, y * x * om + z * s, c + y * y * om, y * z * om - x * s, z * x * om - y * s, z * y * om + x * s, c + z * z * om}, {0, 0, 0}});
}
}  // namespace

bool IsSupportedControllerPackage(const robotcore::config::RobotPackage& pkg) noexcept {
    const int nj = pkg.safety.num_joints;
    if (!pkg.motion.has_jerk_limits || !pkg.safety.kinematics_configured || nj < 3 || nj > 11 ||
        pkg.safety.num_external_axes < 0 || pkg.safety.num_external_axes > 5) return false;
    if (pkg.kinematics.dh_table.num_joints != 0) {
        return pkg.kinematics.num_joints == 6 && pkg.kinematics.dh_table.num_joints == 6 &&
               nj >= 6 && nj <= 8 && nj == 6 + static_cast<int>(pkg.external_axes.size());
    }
    return pkg.ndof_urdf.configured == 1u && robotcore::kinematics::IsValidUrdfChain11(pkg.ndof_urdf) &&
           nj == static_cast<int>(pkg.ndof_urdf.arm_dof) + static_cast<int>(pkg.ndof_urdf.ext_dof) &&
           pkg.safety.num_external_axes == static_cast<int>(pkg.ndof_urdf.ext_dof) &&
           (static_cast<int>(pkg.ndof_urdf.ext_dof) - static_cast<int>(pkg.ndof_urdf.ext_track_count)) <= 2;
}

bool IsLegacy6rStandardDh(const robotcore::config::RobotPackage& pkg) noexcept {
    if (pkg.kinematics.dh_table.num_joints != 6 || pkg.kinematics.num_joints != 6 ||
        pkg.safety.num_joints < 6 || pkg.safety.num_joints > 8 || pkg.ndof_urdf.ext_track_count != 0u) return false;
    for (const auto& ea : pkg.external_axes) if (ea.kind != robotcore::config::ExternalAxisKind::ROTARY) return false;
    return true;
}

bool IsArm6Package(const robotcore::config::RobotPackage& pkg) noexcept {
    if (!pkg.safety.kinematics_configured || pkg.safety.num_joints != 6 || pkg.safety.num_external_axes != 0) return false;
    if (IsLegacy6rStandardDh(pkg)) return robotcore::kinematics::SelectEffectiveIkSolver(pkg.kinematics) != robotcore::kinematics::IKSolverType::AUTO;
    return pkg.ndof_urdf.configured == 1u && robotcore::kinematics::IsValidUrdfChain11(pkg.ndof_urdf) &&
           pkg.ndof_urdf.arm_dof == 6u && pkg.ndof_urdf.ext_dof == 0u && pkg.ndof_urdf.positioner_configured == 0u &&
           pkg.ndof_urdf.task_mask == robotcore::kinematics::TaskSpaceMask::SE3_6DOF && ComputeJointKindMask11(pkg) == 0u;
}
robotcore::trajectory::JointMotionCap6 ToMotionCap6(const robotcore::trajectory::JointMotionCapN& cap_n) noexcept {
    robotcore::trajectory::JointMotionCap6 out{}; for (std::size_t i = 0; i < 6u; ++i) { out.qd_max_rad_s[i] = cap_n.qd_max_rad_s[i]; out.qdd_max_rad_s2[i] = cap_n.qdd_max_rad_s2[i]; } return out;
}
bool ComputePackageFk6(const robotcore::config::RobotPackage& pkg, const std::array<double, 6>& q6,
                       const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                       robotcore::kinematics::FkTransform& out_fk) noexcept {
    if (IsLegacy6rStandardDh(pkg)) return robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q6, tcp_xyz_mm, tcp_rpy_rad, out_fk);
    if (!IsArm6Package(pkg)) return false;
    return robotcore::kinematics::ComputeNdofArmFk(pkg.ndof_urdf, {q6[0], q6[1], q6[2], q6[3], q6[4], q6[5]}, tcp_xyz_mm, tcp_rpy_rad, out_fk) == robotcore::kinematics::NdofStatus::OK;
}
bool ComputePackageJacobian6(const robotcore::config::RobotPackage& pkg, const std::array<double, 6>& q6,
                             const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                             robotcore::kinematics::GeometricJacobian& out_jac) noexcept {
    if (IsLegacy6rStandardDh(pkg)) return robotcore::kinematics::ComputeGeometricJacobian(pkg.kinematics, q6, tcp_xyz_mm, tcp_rpy_rad, out_jac);
    if (!IsArm6Package(pkg)) return false;
    robotcore::kinematics::NdofJacobian6x11 j11{};
    if (robotcore::kinematics::ComputeNdofArmJacobian(pkg.ndof_urdf, {q6[0], q6[1], q6[2], q6[3], q6[4], q6[5]}, tcp_xyz_mm, tcp_rpy_rad, j11) != robotcore::kinematics::NdofStatus::OK) return false;
    robotcore::kinematics::GeometricJacobian cand{};
    for (std::size_t r = 0; r < 6u; ++r) {
        for (std::size_t c = 0; c < 6u; ++c) {
            const double v = j11[11u * r + c];
            if (!std::isfinite(v)) return false;
            cand[6u * r + c] = v;
        }
    }
    out_jac = cand; return true;
}
bool SolvePackageIk6(const robotcore::config::RobotPackage& pkg, const robotcore::kinematics::FkTransform& target_tf,
                     const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                     const std::array<double, 6>& seed_q, robotcore::kinematics::PieperIkSolutionSet& out_set) noexcept {
    if (IsLegacy6rStandardDh(pkg)) return robotcore::kinematics::SolveRobotIk6(pkg.kinematics, target_tf, tcp_xyz_mm, tcp_rpy_rad, out_set, &seed_q) == robotcore::kinematics::PieperIkStatus::OK;
    if (!IsArm6Package(pkg)) return false;
    robotcore::kinematics::NdofIkSolutionSetPod nset{};
    if (robotcore::kinematics::SolveNdofArmIk(pkg.ndof_urdf, target_tf, tcp_xyz_mm, tcp_rpy_rad, {seed_q[0], seed_q[1], seed_q[2], seed_q[3], seed_q[4], seed_q[5]}, nset) != robotcore::kinematics::NdofStatus::OK || nset.count == 0u) return false;
    robotcore::kinematics::PieperIkSolutionSet cand{}; cand.count = std::min<uint8_t>(nset.count, 8u);
    for (uint8_t k = 0; k < cand.count; ++k) {
        const auto& src = nset.solutions[k]; auto& dst = cand.solutions[k];
        for (std::size_t j = 0; j < 6u; ++j) dst.q[j] = src.q[j];
        dst.pos_residual_mm = src.pos_residual_mm; dst.ori_residual_rad = src.ori_residual_rad; dst.valid = (src.valid != 0u);
    }
    out_set = cand; return true;
}
bool SolvePackageNearestIk6(const robotcore::config::RobotPackage& pkg, const robotcore::kinematics::FkTransform& target_tf,
                            const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                            const std::array<double, 6>& seed_q, std::array<double, 6>& out_q) noexcept {
    if (IsLegacy6rStandardDh(pkg)) {
        if (robotcore::kinematics::SelectEffectiveIkSolver(pkg.kinematics) == robotcore::kinematics::IKSolverType::NUMERICAL) {
            robotcore::kinematics::NumericalIkSolutionPod ns{}; if (robotcore::kinematics::SolveNumericalIk6(pkg.kinematics, target_tf, tcp_xyz_mm, tcp_rpy_rad, seed_q, ns, {}) == robotcore::kinematics::PieperIkStatus::OK && ns.valid) { out_q = ns.q; return true; }
        }
        robotcore::kinematics::PieperIkSolutionSet set{}; robotcore::kinematics::PieperIkSolution best{};
        if (robotcore::kinematics::SolveRobotIk6(pkg.kinematics, target_tf, tcp_xyz_mm, tcp_rpy_rad, set, &seed_q) != robotcore::kinematics::PieperIkStatus::OK ||
            robotcore::kinematics::SelectNearestPieperSolution(set, seed_q, best) != robotcore::kinematics::PieperIkStatus::OK) return false;
        out_q = best.q; return true;
    }
    if (!IsArm6Package(pkg)) return false;
    robotcore::kinematics::NdofIkSolutionPod wsol{};
    const bool w_ok = (robotcore::kinematics::SolveNdofWorkcellIk(pkg.ndof_urdf, target_tf, tcp_xyz_mm, tcp_rpy_rad, {seed_q[0], seed_q[1], seed_q[2], seed_q[3], seed_q[4], seed_q[5]}, wsol) == robotcore::kinematics::NdofStatus::OK) && (wsol.valid != 0u);
    auto set_q = [&](const auto& src) noexcept { for (std::size_t i = 0; i < 6u; ++i) out_q[i] = src[i]; return true; };
    double w_d2 = 0.0, md = 0.0;
    if (w_ok) { for (std::size_t i = 0; i < 6u; ++i) { const double d = wsol.q[i] - seed_q[i]; md = std::max(md, std::fabs(d)); w_d2 += d * d; } if (md <= 0.35) return set_q(wsol.q); }
    robotcore::kinematics::PieperIkSolutionSet set{};
    if (SolvePackageIk6(pkg, target_tf, tcp_xyz_mm, tcp_rpy_rad, seed_q, set) && set.count > 0u && set.solutions[0].valid) {
        double s_d2 = 0.0; for (std::size_t i = 0; i < 6u; ++i) { const double d = set.solutions[0].q[i] - seed_q[i]; s_d2 += d * d; }
        if (!w_ok || s_d2 <= w_d2) return set_q(set.solutions[0].q);
    }
    return w_ok ? set_q(wsol.q) : false;
}

const robotcore::kinematics::UrdfChain11Pod* OptionalNdofChainPtr(const robotcore::config::RobotPackage& pkg) noexcept {
    return (!IsLegacy6rStandardDh(pkg) && pkg.ndof_urdf.configured == 1u) ? &pkg.ndof_urdf : nullptr;
}

uint16_t ComputeJointKindMask11(const robotcore::config::RobotPackage& pkg) noexcept {
    uint16_t mask = 0u;
    if (pkg.ndof_urdf.configured == 1u) {
        for (int i = 0; i < pkg.safety.num_joints && i < 11; ++i)
            if (pkg.ndof_urdf.joints[static_cast<std::size_t>(i)].kind == JointKind::PRISMATIC)
                mask = static_cast<uint16_t>(mask | static_cast<uint16_t>(1u << static_cast<unsigned>(i)));
    }
    return mask;
}

robotcore::safety::SafetyKinematicsModelPod BuildPackageSafetyModel(const robotcore::config::RobotPackage& pkg) noexcept {
    return (IsLegacy6rStandardDh(pkg) || pkg.ndof_urdf.configured != 1u) ? robotcore::safety::SafetyKinematicsModelPod{} : robotcore::safety::BuildSafetyKinematicsModel(pkg.ndof_urdf);
}

bool VerifyPoseShield11Pkg(const robotcore::config::RobotPackage& pkg, const std::array<double, 11>& q11) noexcept {
    const robotcore::safety::SafetyShield shield(pkg.safety, BuildPackageSafetyModel(pkg));
    robotcore::safety::SafetyInput in{}; in.estop_active = false; in.timestamp_ns = in.last_feedback_ns = in.command_ts_ns = 1000000ULL;
    for (int i = 0; i < pkg.safety.num_joints && i < 11; ++i) in.current_q[static_cast<std::size_t>(i)] = in.target_q[static_cast<std::size_t>(i)] = q11[static_cast<std::size_t>(i)];
    return shield.Verify(in).verdict == robotcore::safety::Verdict::ACCEPT;
}

robotcore::trajectory::JointMotionCapN DeriveNdofMotionCapN(const robotcore::config::RobotPackage& pkg, bool is_t1) noexcept {
    const auto& sc = pkg.safety; robotcore::trajectory::JointMotionCapN cn{};
    const double vel_ratio = is_t1 ? jobs::MotionSimRunner::kManualT1MaxScale : 0.95, acc_ratio = is_t1 ? 0.50 : 0.80;
    const uint16_t pmask = ComputeJointKindMask11(pkg);
    double tcp_cap_mm_s = is_t1 ? 250.0 : 0.0;
    if (sc.check_process && sc.travel_speed_max_mm_s > 0.0) tcp_cap_mm_s = (tcp_cap_mm_s > 0.0) ? std::min(tcp_cap_mm_s, sc.travel_speed_max_mm_s) : sc.travel_speed_max_mm_s;
    double reach_mm = std::hypot(sc.tcp_xyz_mm[0], std::hypot(sc.tcp_xyz_mm[1], sc.tcp_xyz_mm[2]));
    if (IsLegacy6rStandardDh(pkg)) {
        for (const auto& link : sc.dh) reach_mm += std::fabs(link.a_mm) + std::fabs(link.d_mm);
    } else if (pkg.ndof_urdf.configured == 1u) {
        reach_mm += std::hypot(pkg.ndof_urdf.flange_xyz_mm[0], std::hypot(pkg.ndof_urdf.flange_xyz_mm[1], pkg.ndof_urdf.flange_xyz_mm[2]));
        for (uint8_t i = 0; i < pkg.ndof_urdf.arm_dof; ++i) {
            const auto& j = pkg.ndof_urdf.joints[i];
            reach_mm += std::hypot(j.origin_xyz_mm[0], std::hypot(j.origin_xyz_mm[1], j.origin_xyz_mm[2]));
        }
        reach_mm = std::max(reach_mm, 300.0);
    }
    const int arm_n = (pkg.ndof_urdf.configured == 1u) ? static_cast<int>(pkg.ndof_urdf.arm_dof) : 6;
    const double qd_proc_rev = (tcp_cap_mm_s > 0.0 && reach_mm > 1e-9) ? (0.80 * tcp_cap_mm_s) / (static_cast<double>(std::max(1, arm_n)) * reach_mm) : 1.0e9;
    const double qd_proc_pris_m_s = (tcp_cap_mm_s > 0.0) ? (0.80 * tcp_cap_mm_s * 1.0e-3) : 1.0e9;
    for (int i = 0; i < sc.num_joints && i < 11; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const bool is_pris = ((pmask >> static_cast<unsigned>(i)) & 1u) != 0u;
        double v_cap = vel_ratio * sc.qd_max[u];
        if (is_pris) {
            if (is_t1) v_cap = std::min(v_cap, kIsoT1MaxPrismaticVelMPerS);
            if (i < arm_n || pkg.ndof_urdf.ext_track_count > 0u) v_cap = std::min(v_cap, qd_proc_pris_m_s);
        } else if (i < arm_n) v_cap = std::min(v_cap, qd_proc_rev);
        cn.qd_max_rad_s[u] = v_cap;
        cn.qdd_max_rad_s2[u] = acc_ratio * sc.qdd_max[u];
    }
    return cn;
}

std::array<double, 11> BuildPackageHomeJoints11(const robotcore::config::RobotPackage& pkg) noexcept {
    std::array<double, 11> h{};
    for (std::size_t i = 0; i < pkg.kinematics.home_position.size() && i < 11u; ++i) h[i] = pkg.kinematics.home_position[i];
    const std::size_t ext_base = (pkg.ndof_urdf.configured == 1u) ? static_cast<std::size_t>(pkg.ndof_urdf.arm_dof) : 6u;
    for (std::size_t k = 0; k < pkg.external_axes.size() && (ext_base + k) < 11u; ++k) h[ext_base + k] = pkg.external_axes[k].home_rad;
    return h;
}

bool ComputeAuthoritativeTcpPose11(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& active_tool,
                                   const std::array<double, 11>& q11, std::array<double, 3>& out_xyz_mm, std::array<double, 3>& out_rpy_rad) noexcept {
    if (IsLegacy6rStandardDh(pkg)) return ComputeAuthoritativeTcpPose(pkg, active_tool, {q11[0], q11[1], q11[2], q11[3], q11[4], q11[5]}, out_xyz_mm, out_rpy_rad);
    if (active_tool.frame_id != "base" || pkg.ndof_urdf.configured != 1u || !MatchesCertifiedSafetyTcp(active_tool.tcp_xyz_mm, active_tool.tcp_rpy_rad, pkg.safety)) return false;
    std::array<double, 11> qc{};
    for (int i = 0; i < pkg.safety.num_joints && i < 11; ++i) {
        if (!std::isfinite(q11[static_cast<std::size_t>(i)])) return false;
        qc[static_cast<std::size_t>(i)] = q11[static_cast<std::size_t>(i)];
    }
    robotcore::kinematics::FkTransform wp{}, fk{}; robotcore::kinematics::NdofJacobian6x11 jr{};
    if (robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(pkg.ndof_urdf, qc, active_tool.tcp_xyz_mm, active_tool.tcp_rpy_rad, wp, jr, &fk) !=
        robotcore::kinematics::NdofStatus::OK) return false;
    const double cp = std::hypot(fk[0], fk[4]), pitch = std::atan2(-fk[8], cp);
    const double roll = (cp > 1e-9) ? std::atan2(fk[9], fk[10]) : ((-fk[8] >= 0.0) ? std::atan2(fk[1], fk[5]) : std::atan2(-fk[1], fk[5]));
    out_xyz_mm = {CleanZ(fk[3]), CleanZ(fk[7]), CleanZ(fk[11])};
    out_rpy_rad = {CleanZ(roll), CleanZ(pitch), CleanZ((cp > 1e-9) ? std::atan2(fk[4], fk[0]) : 0.0)};
    return true;
}

bool BuildNdofCapsules11(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
                         const std::array<double, 11>& q11, std::array<NdofCapsule3D, 16>& out_caps, std::size_t& out_count,
                         const CapsuleRadiiConfig* radii, double safety_margin_mm) noexcept {
    out_count = 0;
    if (tool.frame_id != "base" || !Fin3(tool.tcp_xyz_mm, 5000.0) || !Fin3(tool.tcp_rpy_rad, 100.0) ||
        !std::isfinite(safety_margin_mm) || safety_margin_mm < 0.0 ||
        pkg.ndof_urdf.configured != 1u || !robotcore::kinematics::IsValidUrdfChain11(pkg.ndof_urdf)) return false;
    const auto& ch = pkg.ndof_urdf; const int nj = static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof);
    const CapsuleRadiiConfig def_radii{};
    const CapsuleRadiiConfig& rc = (radii != nullptr) ? *radii : def_radii;
    if (!ValidateCapsuleRadiiConfig(rc, static_cast<std::size_t>(ch.arm_dof))) return false;
    for (int i = 0; i < nj; ++i) if (!std::isfinite(q11[static_cast<std::size_t>(i)])) return false;
    R34 tf{}; std::array<double, 3> prev{0.0, 0.0, 0.0}; int link_id = 0; uint8_t step_slot = 0u;
    auto push_seg = [&](std::array<double, 3>& a, const std::array<double, 3>& b, double rad, int lid, bool torch, uint8_t sid, bool stat = true) noexcept {
        const double ml = (stat && !torch && out_count > 0u) ? std::max(1.0, rad + out_caps[out_count - 1u].radius_mm) : 1.0;
        if (out_count < out_caps.size() && std::hypot(b[0] - a[0], std::hypot(b[1] - a[1], b[2] - a[2])) >= ml) { out_caps[out_count++] = {a, b, rad, lid, torch, sid}; a = b; }
    };
    auto step_one = [&](std::size_t idx, double rad) noexcept -> bool {
        const auto& j = ch.joints[idx]; const R34 pre = Mul34(tf, Rpy34(j.origin_xyz_mm, j.origin_rpy_rad));
        const std::array<double, 3> p_pre{pre.p[0], pre.p[1], pre.p[2]};
        if (!Fin3(p_pre)) return false;
        const uint8_t sid = static_cast<uint8_t>(2u * step_slot++);
        push_seg(prev, p_pre, rad, link_id, false, sid);
        if (j.kind == JointKind::REVOLUTE) tf = AxisRot34(pre, j.axis, j.sign * q11[idx]);
        else {
            const double d_mm = 1000.0 * j.sign * q11[idx]; tf = pre;
            for (int r = 0; r < 3; ++r) tf.p[r] += d_mm * (pre.r[3 * r] * j.axis[0] + pre.r[3 * r + 1] * j.axis[1] + pre.r[3 * r + 2] * j.axis[2]);
            const std::array<double, 3> p_post{tf.p[0], tf.p[1], tf.p[2]};
            if (!Fin3(p_post)) return false;
            if (std::fabs(d_mm) >= 1.0) push_seg(prev, p_post, rad, std::max(1, link_id), false, static_cast<uint8_t>(sid + 1u), false);
        }
        ++link_id; return true;
    };
    for (uint8_t k = 0; k < ch.ext_track_count; ++k) if (!step_one(static_cast<std::size_t>(ch.arm_dof + k), rc.track_radius_mm)) return false;
    for (uint8_t i = 0; i < ch.arm_dof; ++i) {
        const double link_r = (rc.link_count > 0u) ? rc.link_radii_mm[i] : std::max(26.0, 48.0 - 4.0 * static_cast<double>(i));
        if (!step_one(static_cast<std::size_t>(i), link_r)) return false;
    }
    const R34 fl = Mul34(tf, Rpy34(ch.flange_xyz_mm, ch.flange_rpy_rad)), tcp = Mul34(fl, Rpy34(tool.tcp_xyz_mm, tool.tcp_rpy_rad));
    const std::array<double, 3> p_fl{fl.p[0], fl.p[1], fl.p[2]}, p_tcp{tcp.p[0], tcp.p[1], tcp.p[2]};
    if (!Fin3(p_fl) || !Fin3(p_tcp)) return false;
    const double fl_dist = std::hypot(p_fl[0] - prev[0], std::hypot(p_fl[1] - prev[1], p_fl[2] - prev[2]));
    const double fl_min_sep = (out_count > 0u) ? std::max(1.0, out_caps[out_count - 1u].radius_mm + rc.torch_radius_mm + safety_margin_mm) : 1.0;
    if (fl_dist >= fl_min_sep && out_count + 1u < out_caps.size()) {
        out_caps[out_count++] = {prev, p_fl, rc.flange_radius_mm, std::max(1, link_id), false, 24u};
        prev = p_fl;
    }
    if (out_count < out_caps.size()) out_caps[out_count++] = {prev, p_tcp, rc.torch_radius_mm, std::max(1, link_id + 1), true, 25u};
    return out_count >= 1u;
}

jobs::MotionStatus PlanNdofCartesianJog(const robotcore::config::RobotPackage& pkg, const robotcore::trajectory::JointMotionLimitsN& t1_limits_n,
                                        const std::array<double, 11>& start_q11, double dx_mm, double dy_mm, double dz_mm,
                                        double speed_scale, robotcore::trajectory::JointPtpNPlan& out_plan) noexcept {
    out_plan = {};
    if (!std::isfinite(dx_mm) || !std::isfinite(dy_mm) || !std::isfinite(dz_mm) ||
        !std::isfinite(speed_scale) || speed_scale <= 0.0 || speed_scale > jobs::MotionSimRunner::kManualT1MaxScale) return jobs::MotionStatus::INVALID_ARGUMENT;
    const double dist_mm = std::hypot(dx_mm, std::hypot(dy_mm, dz_mm)), rel = std::min(0.99, speed_scale / jobs::MotionSimRunner::kManualT1MaxScale);
    if (dist_mm > 500.0) return jobs::MotionStatus::INVALID_ARGUMENT;
    const int nj = pkg.safety.num_joints;
    if (dist_mm <= 1.0e-6) return (robotcore::trajectory::PlanJointPtpN(t1_limits_n, {start_q11, start_q11, rel, nj, {}}, out_plan) == robotcore::trajectory::PtpNPlanStatus::OK) ? jobs::MotionStatus::OK : jobs::MotionStatus::PLAN_FAILED;
    if (IsArm6Package(pkg) && !IsLegacy6rStandardDh(pkg)) {
        std::array<double, 11> q_step{start_q11[0], start_q11[1], start_q11[2], start_q11[3], start_q11[4], start_q11[5]}; robotcore::kinematics::FkTransform cur_fk{};
        if (!ComputePackageFk6(pkg, {q_step[0], q_step[1], q_step[2], q_step[3], q_step[4], q_step[5]}, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, cur_fk)) return jobs::MotionStatus::IK_FAILED;
        const int n_sub = std::clamp(static_cast<int>(std::ceil(dist_mm / 10.0)), 1, 50);
        for (int s = 1; s <= n_sub; ++s) {
            const double f = static_cast<double>(s) / static_cast<double>(n_sub); robotcore::kinematics::FkTransform tgt = cur_fk; tgt[3] += f * dx_mm; tgt[7] += f * dy_mm; tgt[11] += f * dz_mm;
            robotcore::kinematics::NdofIkSolutionPod wsol{};
            if (robotcore::kinematics::SolveNdofWorkcellIk(pkg.ndof_urdf, tgt, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, q_step, wsol) != robotcore::kinematics::NdofStatus::OK || !wsol.valid) return jobs::MotionStatus::IK_FAILED;
            for (std::size_t i = 0; i < 6u; ++i) if (std::fabs(wsol.q[i] - q_step[i]) > 0.25) return jobs::MotionStatus::IK_FAILED;
            if (!VerifyPoseShield11Pkg(pkg, wsol.q)) return jobs::MotionStatus::SAFETY_REJECTED; q_step = wsol.q;
        }
        if (robotcore::trajectory::PlanJointPtpN(t1_limits_n, {start_q11, q_step, rel, nj, {}}, out_plan) != robotcore::trajectory::PtpNPlanStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
        const int n_chk = std::clamp(static_cast<int>(std::ceil(dist_mm / 5.0)), 16, 100); const double inv_d2 = 1.0 / (dist_mm * dist_mm);
        for (int k = 0; k <= n_chk; ++k) {
            robotcore::trajectory::JointPtpNSample smp{}; robotcore::kinematics::FkTransform sfk{};
            if (robotcore::trajectory::SampleJointPtpN(out_plan, (out_plan.total_duration * k) / static_cast<double>(n_chk), smp) != robotcore::trajectory::SampleStatus::OK || !VerifyPoseShield11Pkg(pkg, smp.q)) { out_plan = {}; return jobs::MotionStatus::SAFETY_REJECTED; }
            if (!ComputePackageFk6(pkg, {smp.q[0], smp.q[1], smp.q[2], smp.q[3], smp.q[4], smp.q[5]}, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, sfk)) { out_plan = {}; return jobs::MotionStatus::PLAN_FAILED; }
            const double vx = sfk[3] - cur_fk[3], vy = sfk[7] - cur_fk[7], vz = sfk[11] - cur_fk[11], u = std::clamp((vx * dx_mm + vy * dy_mm + vz * dz_mm) * inv_d2, 0.0, 1.0);
            const double dev = std::hypot(vx - u * dx_mm, std::hypot(vy - u * dy_mm, vz - u * dz_mm));
            double tr = 0.0; for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) tr += cur_fk[static_cast<std::size_t>(4 * r + c)] * sfk[static_cast<std::size_t>(4 * r + c)];
            if (!(dev <= 5.0) || !(tr >= 2.9975)) { out_plan = {}; return jobs::MotionStatus::PLAN_FAILED; }
        }
        return jobs::MotionStatus::OK;
    }
    const auto& ch = pkg.ndof_urdf;
    const double total_s = std::max(0.04, dist_mm / std::max(10.0, 220.0 * (speed_scale / jobs::MotionSimRunner::kManualT1MaxScale)));
    const int steps = std::clamp(static_cast<int>(std::ceil(total_s / 0.005)), 8, 200);
    robotcore::kinematics::NdofQpLimitsPod qlim{t1_limits_n.q_min_rad, t1_limits_n.q_max_rad, t1_limits_n.qd_max_rad_s, t1_limits_n.qdd_max_rad_s2, nj, false};
    robotcore::kinematics::NdofQpConfigPod qcfg{}; qcfg.dt_s = total_s / static_cast<double>(steps); qcfg.linear_scale_mm = std::max(100.0, pkg.safety.jacobian_linear_scale_mm);
    for (int i = static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_track_count); i < nj; ++i) qlim.qd_max[static_cast<std::size_t>(i)] = 1.0e-9;
    std::array<double, 11> q_cur = start_q11, qd_cur{};
    for (int i = nj; i < 11; ++i) q_cur[static_cast<std::size_t>(i)] = 0.0;
    const std::array<double, 6> twist{dx_mm / total_s, dy_mm / total_s, dz_mm / total_s, 0.0, 0.0, 0.0};
    for (int s = 0; s < steps; ++s) {
        robotcore::kinematics::FkTransform wp_tcp{}; robotcore::kinematics::NdofJacobian6x11 j_rel{}; robotcore::kinematics::NdofQpSolutionPod sol{};
        if (robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(ch, q_cur, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, wp_tcp, j_rel) != robotcore::kinematics::NdofStatus::OK ||
            robotcore::kinematics::SolveNdofWorkcellQp11(ch, j_rel, wp_tcp, twist, q_cur, qd_cur, qlim, qcfg, sol) != robotcore::kinematics::NdofStatus::OK || !sol.feasible) return jobs::MotionStatus::IK_FAILED;
        q_cur = sol.next_q; qd_cur = sol.dq_dt;
    }
    if (robotcore::trajectory::PlanJointPtpN(t1_limits_n, {start_q11, q_cur, rel, nj, {}}, out_plan) != robotcore::trajectory::PtpNPlanStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
    for (int k = 1; k <= 16; ++k) {
        robotcore::trajectory::JointPtpNSample smp{};
        if (robotcore::trajectory::SampleJointPtpN(out_plan, (out_plan.total_duration * k) / 16.0, smp) != robotcore::trajectory::SampleStatus::OK || !VerifyPoseShield11Pkg(pkg, smp.q)) { out_plan = {}; return jobs::MotionStatus::SAFETY_REJECTED; }
    }
    return jobs::MotionStatus::OK;
}

nlohmann::json BuildRobotCatalogEntryJson(const std::string& model_id, const robotcore::config::RobotPackage& pkg) {
    const int arm_dof = (pkg.ndof_urdf.configured == 1u) ? static_cast<int>(pkg.ndof_urdf.arm_dof) : pkg.kinematics.num_joints;
    return {{"model_id", model_id}, {"robot_name", pkg.kinematics.name}, {"num_joints", pkg.safety.num_joints}, {"arm_dof", arm_dof},
            {"num_external_axes", pkg.safety.num_external_axes}, {"joint_kind_mask11", ComputeJointKindMask11(pkg)},
            {"has_jerk_limits", pkg.motion.has_jerk_limits}, {"default_tcp_xyz_mm", pkg.safety.tcp_xyz_mm}, {"default_tcp_rpy_rad", pkg.safety.tcp_rpy_rad}};
}

nlohmann::json BuildActiveRobotPayloadJson(const std::string& model_id, const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& active_tool) {
    const int arm_dof = (pkg.ndof_urdf.configured == 1u) ? static_cast<int>(pkg.ndof_urdf.arm_dof) : pkg.kinematics.num_joints;
    nlohmann::json names = nlohmann::json::array();
    for (const auto& j : pkg.kinematics.joints) names.push_back(j.name);
    for (const auto& e : pkg.external_axes) names.push_back(e.name);
    return {{"model_id", model_id}, {"robot_name", pkg.kinematics.name}, {"tcp_id", active_tool.tcp_id}, {"frame_id", "base"},
            {"num_joints", pkg.safety.num_joints}, {"arm_dof", arm_dof}, {"num_external_axes", pkg.safety.num_external_axes},
            {"joint_kind_mask11", ComputeJointKindMask11(pkg)}, {"joint_names", std::move(names)}, {"q_min11", pkg.safety.q_min}, {"q_max11", pkg.safety.q_max}};
}

nlohmann::json BuildJointPositionsPayloadJson(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& active_tool,
                                              const std::array<double, 11>& q11, const std::array<double, 11>& qd11,
                                              const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                                              const char* runner_state) {
    std::array<double, 6> q6{}, qd6{}; for (std::size_t i = 0; i < 6u; ++i) { q6[i] = q11[i]; qd6[i] = qd11[i]; }
    const int arm_dof = (pkg.ndof_urdf.configured == 1u) ? static_cast<int>(pkg.ndof_urdf.arm_dof) : pkg.kinematics.num_joints;
    const int arm_n = std::clamp(arm_dof, 0, 11);
    const int active_j = std::clamp(pkg.safety.num_joints, arm_n, 11);
    nlohmann::json joints_rad = nlohmann::json::array();
    for (int i = 0; i < arm_n; ++i) joints_rad.push_back(q11[static_cast<std::size_t>(i)]);
    // Mixed SI units matching q11 / joint_kind_mask11 (bit=0: rad, bit=1: prismatic m); field name matches Studio wire contract.
    nlohmann::json ext_axes_rad = nlohmann::json::array();
    for (int i = arm_n; i < active_j; ++i) ext_axes_rad.push_back(q11[static_cast<std::size_t>(i)]);
    nlohmann::json body{{"q_rad", q6}, {"qd_rad_s", qd6}, {"joints_rad", std::move(joints_rad)}, {"external_axes_rad", std::move(ext_axes_rad)},
                        {"active_joints", pkg.safety.num_joints}, {"arm_dof", arm_dof},
                        {"joint_kind_mask11", ComputeJointKindMask11(pkg)}, {"q11", q11}, {"qd11", qd11}, {"q_min11", pkg.safety.q_min}, {"q_max11", pkg.safety.q_max},
                        {"tcp_id", active_tool.tcp_id}, {"frame_id", active_tool.frame_id}, {"tcp_xyz_mm", tcp_xyz_mm}, {"tcp_rpy_rad", tcp_rpy_rad}};
    if (runner_state != nullptr && runner_state[0] != '\0') body["runner_state"] = runner_state;
    return body;
}

nlohmann::json BuildExternalAxesListJson(const robotcore::config::RobotPackage& pkg, const std::array<double, 11>& q11, const std::array<double, 11>& qd11) {
    nlohmann::json axes = nlohmann::json::array();
    const std::size_t base = (pkg.ndof_urdf.configured == 1u) ? static_cast<std::size_t>(pkg.ndof_urdf.arm_dof) : 6u;
    for (std::size_t k = 0; k < pkg.external_axes.size() && (base + k) < 11u; ++k) {
        const auto& ax = pkg.external_axes[k]; const std::size_t idx = base + k;
        const bool pris = (ax.kind == robotcore::config::ExternalAxisKind::PRISMATIC);
        axes.push_back({{"index", static_cast<int>(idx)}, {"name", ax.name}, {"type", pris ? "prismatic" : "rotary"},
                        {"q_rad", q11[idx]}, {"qd_rad_s", qd11[idx]}, {"q_deg", pris ? 0.0 : (q11[idx] * kRadToDeg)},
                        {"q_mm", pris ? (q11[idx] * 1000.0) : 0.0}, {"q_min_rad", pkg.safety.q_min[idx]}, {"q_max_rad", pkg.safety.q_max[idx]}});
    }
    return axes;
}

}  // namespace robotcontroller::planning
