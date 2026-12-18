#define EIGEN_NO_MALLOC
#include "robotcore/safety/WorkspaceZoneMonitor.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace robotcore::safety {
namespace {
bool Fin(double v) noexcept { return std::isfinite(v); }
bool Fin3(const std::array<double, 3>& a, double cap = 1.0e6) noexcept {
    return Fin(a[0]) && Fin(a[1]) && Fin(a[2]) && std::abs(a[0]) <= cap && std::abs(a[1]) <= cap && std::abs(a[2]) <= cap &&
           (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) <= cap * cap;
}
struct Rigid34 { double r[9]{1, 0, 0, 0, 1, 0, 0, 0, 1}, p[3]{0, 0, 0}; };
Rigid34 Mul34(const Rigid34& a, const Rigid34& b) noexcept {
    Rigid34 c{};
    for (int i = 0; i < 3; ++i) {
        const double a0 = a.r[3 * i], a1 = a.r[3 * i + 1], a2 = a.r[3 * i + 2];
        c.r[3 * i] = a0 * b.r[0] + a1 * b.r[3] + a2 * b.r[6];
        c.r[3 * i + 1] = a0 * b.r[1] + a1 * b.r[4] + a2 * b.r[7];
        c.r[3 * i + 2] = a0 * b.r[2] + a1 * b.r[5] + a2 * b.r[8];
        c.p[i] = a0 * b.p[0] + a1 * b.p[1] + a2 * b.p[2] + a.p[i];
    }
    return c;
}
Rigid34 RpyPose(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) noexcept {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return {{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr}, {xyz[0], xyz[1], xyz[2]}};
}
bool ValidSafetyArm(const SafetyConfig& sc) noexcept {
    if (!sc.kinematics_configured || sc.num_joints < MAX_ROBOT_JOINTS || sc.num_joints > MAX_JOINTS || sc.num_external_axes < 0 ||
        sc.num_external_axes > MAX_EXTERNAL_AXES || sc.num_joints != MAX_ROBOT_JOINTS + sc.num_external_axes || !Fin3(sc.tcp_xyz_mm) || !Fin3(sc.tcp_rpy_rad, 100.0)) return false;
    for (const auto& d : sc.dh)
        if (!Fin(d.a_mm) || std::abs(d.a_mm) > 1.0e6 || !Fin(d.alpha_rad) || !Fin(d.d_mm) || std::abs(d.d_mm) > 1.0e6 || !Fin(d.theta_offset_rad) || (d.sign != 1.0 && d.sign != -1.0)) return false;
    return true;
}
bool ValidNdofArm(const SafetyConfig& sc, const kinematics::UrdfChain11Pod& ch) noexcept {
    return sc.kinematics_configured && kinematics::IsValidUrdfChain11(ch) && sc.num_external_axes == static_cast<int>(ch.ext_dof) &&
           sc.num_joints == static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof) && Fin3(sc.tcp_xyz_mm) && Fin3(sc.tcp_rpy_rad, 100.0);
}
bool EvalArmPoints(const SafetyConfig& sc, const std::array<double, MAX_JOINTS>& q,
                   std::array<double, 3>& out_tcp, std::array<double, 3>& out_flange, std::array<double, 3>& out_wrist) noexcept {
    Rigid34 tf{};
    for (int i = 0; i < MAX_ROBOT_JOINTS; ++i) {
        const auto& d = sc.dh[static_cast<std::size_t>(i)]; const double th = q[static_cast<std::size_t>(i)] * d.sign + d.theta_offset_rad;
        if (!Fin(th)) return false;
        const double ct = std::cos(th), st = std::sin(th), ca = std::cos(d.alpha_rad), sa = std::sin(d.alpha_rad);
        tf = Mul34(tf, {{ct, -st * ca, st * sa, st, ct * ca, -ct * sa, 0.0, sa, ca}, {d.a_mm * ct, d.a_mm * st, d.d_mm}});
        if (i == 3) out_wrist = {tf.p[0], tf.p[1], tf.p[2]};
    }
    out_flange = {tf.p[0], tf.p[1], tf.p[2]};
    const Rigid34 tcp_tf = Mul34(tf, RpyPose(sc.tcp_xyz_mm, sc.tcp_rpy_rad));
    out_tcp = {tcp_tf.p[0], tcp_tf.p[1], tcp_tf.p[2]};
    return Fin3(out_tcp, 1.0e8) && Fin3(out_flange, 1.0e8) && Fin3(out_wrist, 1.0e8);
}
bool EvalNdofPoints(const SafetyConfig& sc, const kinematics::UrdfChain11Pod& ch, const std::array<double, MAX_JOINTS>& q,
                    std::array<double, 3>& out_tcp, std::array<double, 3>& out_flange, std::array<double, 3>& out_wrist) noexcept {
    kinematics::FkTransform tf_tcp{}, tf_fl{};
    if (kinematics::ComputeNdofArmFk(ch, q, sc.tcp_xyz_mm, sc.tcp_rpy_rad, tf_tcp, &tf_fl, &out_wrist) != kinematics::NdofStatus::OK) return false;
    out_tcp = {tf_tcp[3], tf_tcp[7], tf_tcp[11]}; out_flange = {tf_fl[3], tf_fl[7], tf_fl[11]};
    if (ch.ext_track_count > 0u) {
        Rigid34 trk{};
        for (uint8_t k = 0; k < ch.ext_track_count; ++k) {
            const auto u = static_cast<std::size_t>(ch.arm_dof + k); const auto& j = ch.joints[u];
            const Rigid34 pre = Mul34(trk, RpyPose(j.origin_xyz_mm, j.origin_rpy_rad));
            const double inv_n = 1.0 / std::hypot(j.axis[0], std::hypot(j.axis[1], j.axis[2]));
            const double ax = j.axis[0] * inv_n, ay = j.axis[1] * inv_n, az = j.axis[2] * inv_n, a = j.sign * q[u];
            if (j.kind == kinematics::JointKind::REVOLUTE) {
                const double c = std::cos(a), s = std::sin(a), v = 1.0 - c;
                trk = Mul34(pre, {{c + ax * ax * v, ax * ay * v - az * s, ax * az * v + ay * s,
                                   ay * ax * v + az * s, c + ay * ay * v, ay * az * v - ax * s,
                                   az * ax * v - ay * s, az * ay * v + ax * s, c + az * az * v}, {0, 0, 0}});
            } else {
                const double d = 1000.0 * a; trk = pre;
                for (int r = 0; r < 3; ++r) trk.p[r] += d * (pre.r[3 * r] * ax + pre.r[3 * r + 1] * ay + pre.r[3 * r + 2] * az);
            }
        }
        for (auto* pt : {&out_tcp, &out_flange, &out_wrist})
            *pt = {trk.r[0] * (*pt)[0] + trk.r[1] * (*pt)[1] + trk.r[2] * (*pt)[2] + trk.p[0],
                   trk.r[3] * (*pt)[0] + trk.r[4] * (*pt)[1] + trk.r[5] * (*pt)[2] + trk.p[1],
                   trk.r[6] * (*pt)[0] + trk.r[7] * (*pt)[1] + trk.r[8] * (*pt)[2] + trk.p[2]};
    }
    return Fin3(out_tcp, 1.0e8) && Fin3(out_flange, 1.0e8) && Fin3(out_wrist, 1.0e8);
}
double SignedBoxDistWithPose(const CartesianZonePod& z, const Rigid34& oz, const std::array<double, 3>& p_base) noexcept {
    const double dx = p_base[0] - oz.p[0], dy = p_base[1] - oz.p[1], dz = p_base[2] - oz.p[2];
    const double lx = oz.r[0] * dx + oz.r[3] * dy + oz.r[6] * dz, ly = oz.r[1] * dx + oz.r[4] * dy + oz.r[7] * dz, lz = oz.r[2] * dx + oz.r[5] * dy + oz.r[8] * dz;
    return std::max({std::max(lx - z.max_xyz_mm[0], z.min_xyz_mm[0] - lx), std::max(ly - z.max_xyz_mm[1], z.min_xyz_mm[1] - ly), std::max(lz - z.max_xyz_mm[2], z.min_xyz_mm[2] - lz)});
}
bool ValidZonesOnly(int num_joints, const WorkspaceZoneSetPod& zones) noexcept {
    if (zones.cartesian_count > MAX_WORKSPACE_ZONES || zones.axis_count > MAX_WORKSPACE_ZONES) return false;
    for (std::size_t i = 0; i < zones.cartesian_count; ++i) {
        const auto& z = zones.cartesian[i]; if (static_cast<uint8_t>(z.mode) > 3u) return false;
        if (z.mode != ZoneMode::DISABLED && (!Fin3(z.origin_xyz_mm) || !Fin3(z.origin_rpy_rad, 100.0) || !Fin3(z.min_xyz_mm) || !Fin3(z.max_xyz_mm) ||
            z.min_xyz_mm[0] >= z.max_xyz_mm[0] || z.min_xyz_mm[1] >= z.max_xyz_mm[1] || z.min_xyz_mm[2] >= z.max_xyz_mm[2])) return false;
    }
    const uint16_t valid_mask = static_cast<uint16_t>((1u << static_cast<unsigned>(num_joints)) - 1u);
    for (std::size_t i = 0; i < zones.axis_count; ++i) {
        const auto& z = zones.axis[i]; if (static_cast<uint8_t>(z.mode) > 3u) return false;
        if (z.mode == ZoneMode::DISABLED) continue;
        if (z.axis_mask == 0u || (z.axis_mask & static_cast<uint16_t>(~valid_mask)) != 0u) return false;
        for (std::size_t u = 0; u < static_cast<std::size_t>(MAX_JOINTS); ++u) {
            if (!Fin(z.min_rad[u]) || !Fin(z.max_rad[u]) || std::abs(z.min_rad[u]) > 1.0e4 || std::abs(z.max_rad[u]) > 1.0e4) return false;
            if (u < static_cast<std::size_t>(num_joints) && ((z.axis_mask >> static_cast<unsigned>(u)) & 1u) != 0u && z.min_rad[u] >= z.max_rad[u]) return false;
        }
    }
    return true;
}
template <bool HasNdof>
WorkspaceZoneReportPod EvalZoneCommon(const SafetyConfig& sc, const kinematics::UrdfChain11Pod* ndof,
                                      const WorkspaceZoneSetPod& zones, const std::array<double, MAX_JOINTS>& q_rad) noexcept {
    if constexpr (HasNdof) {
        if (!ValidNdofArm(sc, *ndof) || !ValidZonesOnly(sc.num_joints, zones)) return {ZoneVerdict::INVALID_CONFIG, 0u, MonitoredPointKind::NONE, -1, 0u, {}, 0.0};
    } else {
        (void)ndof;
        if (!ValidSafetyArm(sc) || !ValidZonesOnly(sc.num_joints, zones)) return {ZoneVerdict::INVALID_CONFIG, 0u, MonitoredPointKind::NONE, -1, 0u, {}, 0.0};
    }
    for (int i = 0; i < MAX_JOINTS; ++i) {
        const double v = q_rad[static_cast<std::size_t>(i)];
        if (!Fin(v) || std::abs(v) > 1.0e4 || (i >= sc.num_joints && v != 0.0)) return {ZoneVerdict::INVALID_INPUT, 0u, MonitoredPointKind::NONE, -1, 0u, {}, 0.0};
    }
    std::array<double, 3> p_tcp{}, p_flange{}, p_wrist{};
    if constexpr (HasNdof) {
        if (!EvalNdofPoints(sc, *ndof, q_rad, p_tcp, p_flange, p_wrist)) return {ZoneVerdict::INVALID_INPUT, 0u, MonitoredPointKind::NONE, -1, 0u, {}, 0.0};
    } else if (!EvalArmPoints(sc, q_rad, p_tcp, p_flange, p_wrist)) {
        return {ZoneVerdict::INVALID_INPUT, 0u, MonitoredPointKind::NONE, -1, 0u, {}, 0.0};
    }
    uint8_t checked = 0u, perm_cart_id = 0u, perm_ax_id = 0u; bool has_perm_cart = false, has_perm_ax = false;
    MonitoredPointKind perm_cart_kind = MonitoredPointKind::TCP; int8_t perm_viol_ax = -1;
    double min_margin = std::numeric_limits<double>::infinity(), best_perm_cart = min_margin, best_perm_ax = min_margin;
    const std::array<std::array<double, 3>, 3> pts{p_tcp, p_flange, p_wrist};
    const std::array<MonitoredPointKind, 3> kinds{MonitoredPointKind::TCP, MonitoredPointKind::FLANGE, MonitoredPointKind::WRIST_CENTER};
    for (std::size_t i = 0; i < zones.cartesian_count; ++i) {
        const auto& z = zones.cartesian[i]; if (z.mode == ZoneMode::DISABLED) continue;
        ++checked;
        const Rigid34 oz = (z.origin_rpy_rad[0] == 0.0 && z.origin_rpy_rad[1] == 0.0 && z.origin_rpy_rad[2] == 0.0)
            ? Rigid34{{1, 0, 0, 0, 1, 0, 0, 0, 1}, {z.origin_xyz_mm[0], z.origin_xyz_mm[1], z.origin_xyz_mm[2]}} : RpyPose(z.origin_xyz_mm, z.origin_rpy_rad);
        const std::size_t n_pts = z.check_flange_and_wrist ? 3u : 1u;
        if (z.mode == ZoneMode::INSIDE_PERMITTED) {
            double zone_d = -std::numeric_limits<double>::infinity(); MonitoredPointKind zk = MonitoredPointKind::TCP;
            for (std::size_t p = 0; p < n_pts; ++p) { const double d = SignedBoxDistWithPose(z, oz, pts[p]); if (d > zone_d) { zone_d = d; zk = kinds[p]; } }
            if (!has_perm_cart || zone_d < best_perm_cart) { has_perm_cart = true; best_perm_cart = zone_d; perm_cart_id = z.id; perm_cart_kind = zk; }
            continue;
        }
        for (std::size_t p = 0; p < n_pts; ++p) {
            const double d = SignedBoxDistWithPose(z, oz, pts[p]);
            if (z.mode == ZoneMode::INSIDE_STOP) { if (d <= 0.0) return {ZoneVerdict::CARTESIAN_ZONE_VIOLATION, z.id, kinds[p], -1, checked, {}, d}; min_margin = std::min(min_margin, d); }
            else { if (d > 0.0) return {ZoneVerdict::CARTESIAN_ZONE_VIOLATION, z.id, kinds[p], -1, checked, {}, -d}; min_margin = std::min(min_margin, -d); }
        }
    }
    if (has_perm_cart) {
        if (best_perm_cart > 0.0) return {ZoneVerdict::CARTESIAN_ZONE_VIOLATION, perm_cart_id, perm_cart_kind, -1, checked, {}, -best_perm_cart};
        min_margin = std::min(min_margin, -best_perm_cart);
    }
    for (std::size_t i = 0; i < zones.axis_count; ++i) {
        const auto& z = zones.axis[i]; if (z.mode == ZoneMode::DISABLED) continue;
        ++checked; double max_dj = -std::numeric_limits<double>::infinity(); int8_t worst_ax = -1, first_ax = -1;
        for (int j = 0; j < sc.num_joints; ++j) {
            if (((z.axis_mask >> static_cast<unsigned>(j)) & 1u) == 0u) continue;
            if (first_ax < 0) first_ax = static_cast<int8_t>(j);
            const auto u = static_cast<std::size_t>(j); const double dj = std::max(q_rad[u] - z.max_rad[u], z.min_rad[u] - q_rad[u]);
            if (dj > max_dj) { max_dj = dj; worst_ax = static_cast<int8_t>(j); }
        }
        if (z.mode == ZoneMode::INSIDE_STOP) { if (max_dj <= 0.0) return {ZoneVerdict::AXIS_ZONE_VIOLATION, z.id, MonitoredPointKind::NONE, first_ax, checked, {}, max_dj}; min_margin = std::min(min_margin, max_dj); }
        else if (z.mode == ZoneMode::OUTSIDE_STOP) { if (max_dj > 0.0) return {ZoneVerdict::AXIS_ZONE_VIOLATION, z.id, MonitoredPointKind::NONE, worst_ax, checked, {}, -max_dj}; min_margin = std::min(min_margin, -max_dj); }
        else if (!has_perm_ax || max_dj < best_perm_ax) { has_perm_ax = true; best_perm_ax = max_dj; perm_ax_id = z.id; perm_viol_ax = worst_ax; }
    }
    if (has_perm_ax) {
        if (best_perm_ax > 0.0) return {ZoneVerdict::AXIS_ZONE_VIOLATION, perm_ax_id, MonitoredPointKind::NONE, perm_viol_ax, checked, {}, -best_perm_ax};
        min_margin = std::min(min_margin, -best_perm_ax);
    }
    return {ZoneVerdict::CLEAR, 0u, MonitoredPointKind::NONE, -1, checked, {}, Fin(min_margin) ? min_margin : 0.0};
}
}  // namespace
const char* ToString(ZoneVerdict v) noexcept {
    static const char* const k[] = {"CLEAR", "CARTESIAN_ZONE_VIOLATION", "AXIS_ZONE_VIOLATION", "INVALID_CONFIG", "INVALID_INPUT"};
    return static_cast<unsigned>(v) < 5u ? k[static_cast<unsigned>(v)] : "UNKNOWN";
}
const char* ToString(ZoneMode m) noexcept {
    static const char* const k[] = {"DISABLED", "INSIDE_STOP", "OUTSIDE_STOP", "INSIDE_PERMITTED"};
    return static_cast<unsigned>(m) < 4u ? k[static_cast<unsigned>(m)] : "UNKNOWN";
}
bool IsValidWorkspaceZoneSet(const SafetyConfig& sc, const WorkspaceZoneSetPod& zones) noexcept {
    return ValidSafetyArm(sc) && ValidZonesOnly(sc.num_joints, zones);
}
bool IsValidWorkspaceZoneSet(const SafetyConfig& sc, const kinematics::UrdfChain11Pod& ndof_chain, const WorkspaceZoneSetPod& zones) noexcept {
    return ValidNdofArm(sc, ndof_chain) && ValidZonesOnly(sc.num_joints, zones);
}
WorkspaceZoneReportPod EvaluateWorkspaceZones(
    const SafetyConfig& sc, const WorkspaceZoneSetPod& zones, const std::array<double, MAX_JOINTS>& q_rad) noexcept {
    return EvalZoneCommon<false>(sc, nullptr, zones, q_rad);
}
WorkspaceZoneReportPod EvaluateWorkspaceZones(
    const SafetyConfig& sc, const kinematics::UrdfChain11Pod& ndof_chain,
    const WorkspaceZoneSetPod& zones, const std::array<double, MAX_JOINTS>& q_rad_or_m) noexcept {
    return EvalZoneCommon<true>(sc, &ndof_chain, zones, q_rad_or_m);
}
}  // namespace robotcore::safety
