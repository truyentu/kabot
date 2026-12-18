#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "CollisionInternal.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <cmath>

namespace robotcontroller::planning {
namespace {
constexpr double kLegacyRadii6[6] = {50.0, 45.0, 40.0, 38.0, 32.0, 28.0};

bool ValidCheckConfig(const CollisionCheckConfig& c) noexcept {
    return std::isfinite(c.floor_z_mm) && std::isfinite(c.safety_margin_mm) && c.safety_margin_mm >= 0.0 &&
           std::isfinite(c.workpiece_torch_clearance_mm) && c.workpiece_torch_clearance_mm > 0.0 && c.max_scene_age_ns > 0ULL &&
           std::isfinite(c.max_tcp_substep_mm) && c.max_tcp_substep_mm >= 1.0 && c.max_tcp_substep_mm <= 5000.0;
}
double Dist3Mm(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept { return std::hypot(b[0] - a[0], std::hypot(b[1] - a[1], b[2] - a[2])); }

double SegSegDistMm(const std::array<double, 3>& p1, const std::array<double, 3>& q1, const std::array<double, 3>& p2, const std::array<double, 3>& q2) noexcept {
    const double d1x = q1[0] - p1[0], d1y = q1[1] - p1[1], d1z = q1[2] - p1[2], d2x = q2[0] - p2[0], d2y = q2[1] - p2[1], d2z = q2[2] - p2[2];
    const double rx = p1[0] - p2[0], ry = p1[1] - p2[1], rz = p1[2] - p2[2], a = d1x * d1x + d1y * d1y + d1z * d1z, e = d2x * d2x + d2y * d2y + d2z * d2z, f = d2x * rx + d2y * ry + d2z * rz;
    double s = 0.0, t = 0.0;
    if (a <= 1e-12 && e > 1e-12) t = std::clamp(f / e, 0.0, 1.0);
    else if (a > 1e-12) {
        const double c = d1x * rx + d1y * ry + d1z * rz;
        if (e <= 1e-12) s = std::clamp(-c / a, 0.0, 1.0);
        else {
            const double b = d1x * d2x + d1y * d2y + d1z * d2z, denom = a * e - b * b;
            if (denom > 1e-12) s = std::clamp((b * f - c * e) / denom, 0.0, 1.0);
            t = (b * s + f) / e;
            if (t < 0.0) { t = 0.0; s = std::clamp(-c / a, 0.0, 1.0); }
            else if (t > 1.0) { t = 1.0; s = std::clamp((b - c) / a, 0.0, 1.0); }
        }
    }
    return std::hypot(rx + d1x * s - d2x * t, std::hypot(ry + d1y * s - d2y * t, rz + d1z * s - d2z * t));
}
bool BuildCapsules(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const std::array<double, 6>& q,
                   const CapsuleRadiiConfig& rc, std::array<NdofCapsule3D, 16>& caps, std::size_t& count) noexcept {
    count = 0;
    if (!ValidateCapsuleRadiiConfig(rc, 6u) || tool.frame_id != "base" || !detail::BoundedPt(tool.tcp_xyz_mm, 5000.0) || !detail::BoundedPt(tool.tcp_rpy_rad, 100.0) ||
        pkg.kinematics.dh_table.convention != robotcore::kinematics::DHConvention::STANDARD_DH) return false;
    for (double v : q) if (!std::isfinite(v)) return false;
    robotcore::kinematics::FkTransform fk_tcp{}, fk_flange{};
    if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_tcp) ||
        !robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q, {0, 0, 0}, {0, 0, 0}, fk_flange)) return false;
    std::array<std::array<double, 3>, 7> origins{};
    std::array<double, 16> t_cur{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    for (std::size_t i = 0; i < 6u; ++i) {
        const auto& dh = pkg.kinematics.dh_table.params[i];
        const double th = dh.sign * q[i] + dh.theta_offset, ct = std::cos(th), st = std::sin(th), ca = std::cos(dh.alpha), sa = std::sin(dh.alpha);
        t_cur = detail::Mul4x4(t_cur, {ct, -st * ca, st * sa, dh.a * ct, st, ct * ca, -ct * sa, dh.a * st, 0.0, sa, ca, dh.d, 0.0, 0.0, 0.0, 1.0});
        origins[i + 1u] = {t_cur[3], t_cur[7], t_cur[11]};
        if (!detail::BoundedPt(origins[i + 1u])) return false;
    }
    const std::array<double, 3> p_tcp{fk_tcp[3], fk_tcp[7], fk_tcp[11]};
    if (!detail::BoundedPt(p_tcp) || std::hypot(origins[6][0] - fk_flange[3], std::hypot(origins[6][1] - fk_flange[7], origins[6][2] - fk_flange[11])) > 1e-2) return false;
    std::array<double, 3> prev = origins[0];
    for (std::size_t i = 0; i < 6u; ++i) {
        const auto& nxt = origins[i + 1u];
        if (std::hypot(nxt[0] - prev[0], std::hypot(nxt[1] - prev[1], nxt[2] - prev[2])) < 1.0) continue;
        const double link_r = (rc.link_count == 6u) ? rc.link_radii_mm[i] : kLegacyRadii6[i];
        caps[count++] = {prev, nxt, link_r, static_cast<int>(i), false, static_cast<uint8_t>(i)}; prev = nxt;
    }
    caps[count++] = {origins[6], p_tcp, rc.torch_radius_mm, 6, true, 6u};
    return true;
}
bool BuildArm6Capsules(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const std::array<double, 6>& q,
                       const CapsuleRadiiConfig& rc, double safety_margin_mm, std::array<NdofCapsule3D, 16>& caps, std::size_t& count) noexcept {
    if (IsLegacy6rStandardDh(pkg)) return BuildCapsules(pkg, tool, q, rc, caps, count) && count >= 2u;
    if (IsArm6Package(pkg)) return BuildNdofCapsules11(pkg, tool, {q[0], q[1], q[2], q[3], q[4], q[5]}, caps, count, &rc, safety_margin_mm) && count >= 2u;
    count = 0; return false;
}
CollisionReport CheckCapsulesAgainstScene(const std::array<NdofCapsule3D, 16>& caps, std::size_t n_caps,
                                          const ValidatedSceneView& scene, uint64_t now_ns,
                                          const CollisionCheckConfig& cfg, bool allow_wp) noexcept {
    if (scene.ts_ns == 0ULL || now_ns < scene.ts_ns || (now_ns - scene.ts_ns) > cfg.max_scene_age_ns) return {CollisionVerdict::SCENE_STALE, "world_snapshot", 0, -1, 0.0};
    double min_clr = 1.0e9;
    for (std::size_t c = 0; c < n_caps; ++c) {
        if (caps[c].link_idx == 0) continue;
        const double z = std::min(caps[c].p0[2], caps[c].p1[2]) - caps[c].radius_mm - cfg.safety_margin_mm - cfg.floor_z_mm;
        if (!std::isfinite(z)) return {CollisionVerdict::INVALID_INPUT, "floor", 0, caps[c].link_idx, 0.0};
        min_clr = std::min(min_clr, z); if (z < 0.0) return {CollisionVerdict::FLOOR_COLLISION, "floor", 0, caps[c].link_idx, z};
    }
    for (std::size_t a = 0; a < n_caps; ++a)
        for (std::size_t b = a + 2u; b < n_caps; ++b) {
            const double clr = SegSegDistMm(caps[a].p0, caps[a].p1, caps[b].p0, caps[b].p1) - (caps[a].radius_mm + caps[b].radius_mm + cfg.safety_margin_mm);
            if (!std::isfinite(clr)) return {CollisionVerdict::INVALID_INPUT, "self_link", 0, caps[b].link_idx, 0.0};
            min_clr = std::min(min_clr, clr); if (clr < 0.0) return {CollisionVerdict::SELF_COLLISION, "self_link", 0, caps[b].link_idx, clr};
        }
    for (const auto& obb : scene.obstacles_base)
        for (std::size_t c = 0; c < n_caps; ++c) {
            if (caps[c].link_idx == 0 && obb.kind == "table") continue;
            const double d = SegmentToObbDistanceMm(caps[c].p0, caps[c].p1, obb);
            if (!std::isfinite(d) || d < 0.0) return {CollisionVerdict::INVALID_INPUT, obb.obstacle_id, 0, caps[c].link_idx, d};
            const double clr = d - ((allow_wp && obb.kind == "workpiece" && caps[c].is_torch) ? cfg.workpiece_torch_clearance_mm : (caps[c].radius_mm + cfg.safety_margin_mm));
            if (!std::isfinite(clr)) return {CollisionVerdict::INVALID_INPUT, obb.obstacle_id, 0, caps[c].link_idx, 0.0};
            min_clr = std::min(min_clr, clr); if (clr < 0.0) return {CollisionVerdict::OBB_COLLISION, obb.obstacle_id, 0, caps[c].link_idx, clr};
        }
    return {CollisionVerdict::CLEAR, "", 0, -1, min_clr};
}
int FindCapSlot(const NdofCapsule3D& a, const std::array<NdofCapsule3D, 16>& cur, std::size_t cn) noexcept {
    for (std::size_t j = 0; j < cn; ++j) if (a.slot_id == cur[j].slot_id && a.is_torch == cur[j].is_torch) return static_cast<int>(j);
    return -1;
}
double MaxCapsuleDispMm(const std::array<NdofCapsule3D, 16>& p, std::size_t pn, const std::array<NdofCapsule3D, 16>& c, std::size_t cn) noexcept {
    double md = (pn > 0u && cn > 0u) ? std::max(Dist3Mm(p[pn - 1u].p0, c[cn - 1u].p0), Dist3Mm(p[pn - 1u].p1, c[cn - 1u].p1)) : 0.0;
    for (std::size_t i = 0; i < pn; ++i) {
        const int j = FindCapSlot(p[i], c, cn);
        const double d = (j >= 0) ? std::max(Dist3Mm(p[i].p0, c[static_cast<std::size_t>(j)].p0), Dist3Mm(p[i].p1, c[static_cast<std::size_t>(j)].p1)) : Dist3Mm(p[i].p0, p[i].p1);
        if (!std::isfinite(d)) return d; md = std::max(md, d);
    }
    for (std::size_t j = 0; j < cn; ++j) if (FindCapSlot(c[j], p, pn) < 0) { const double d = Dist3Mm(c[j].p0, c[j].p1); if (!std::isfinite(d)) return d; md = std::max(md, d); }
    return md;
}
CollisionReport CheckSweptTransition(const std::array<NdofCapsule3D, 16>& prev, std::size_t pn, const std::array<NdofCapsule3D, 16>& cur, std::size_t cn,
                                     const ValidatedSceneView& scene, const CollisionCheckConfig& cfg, bool allow_wp, double& min_clr) noexcept {
    if (scene.obstacles_base.empty()) return {CollisionVerdict::CLEAR, "", 0, -1, min_clr};
    for (std::size_t i = 0; i < pn; ++i) {
        const int bi = FindCapSlot(prev[i], cur, cn); if (bi < 0) continue;
        const auto& cb = cur[static_cast<std::size_t>(bi)];
        const std::array<double, 3> m0{0.5 * (prev[i].p0[0] + prev[i].p1[0]), 0.5 * (prev[i].p0[1] + prev[i].p1[1]), 0.5 * (prev[i].p0[2] + prev[i].p1[2])};
        const std::array<double, 3> m1{0.5 * (cb.p0[0] + cb.p1[0]), 0.5 * (cb.p0[1] + cb.p1[1]), 0.5 * (cb.p0[2] + cb.p1[2])};
        const std::array<double, 3> s0a[3]{prev[i].p0, prev[i].p1, m0}, s1a[3]{cb.p0, cb.p1, m1};
        const double rad = std::max(prev[i].radius_mm, cb.radius_mm);
        for (int q = 0; q < 3; ++q) {
            if (Dist3Mm(s0a[q], s1a[q]) <= 1.0e-6) continue;
            for (const auto& obb : scene.obstacles_base) {
                if (prev[i].link_idx == 0 && obb.kind == "table") continue;
                const double d = SegmentToObbDistanceMm(s0a[q], s1a[q], obb);
                if (!std::isfinite(d) || d < 0.0) return {CollisionVerdict::INVALID_INPUT, obb.obstacle_id, 0, prev[i].link_idx, d};
                const double clr = d - ((allow_wp && obb.kind == "workpiece" && prev[i].is_torch) ? cfg.workpiece_torch_clearance_mm : (rad + cfg.safety_margin_mm));
                if (!std::isfinite(clr)) return {CollisionVerdict::INVALID_INPUT, obb.obstacle_id, 0, prev[i].link_idx, 0.0};
                min_clr = std::min(min_clr, clr); if (clr < 0.0) return {CollisionVerdict::OBB_COLLISION, obb.obstacle_id, 0, prev[i].link_idx, clr};
            }
        }
    }
    return {CollisionVerdict::CLEAR, "", 0, -1, min_clr};
}
template <typename EvalFn>
CollisionReport CheckSweptContinuousSegment(double dur, std::size_t s_idx, bool is_weld, const ValidatedSceneView& scene,
                                            const CollisionCheckConfig& cfg, EvalFn&& eval_at_t, double& min_clr) noexcept {
    std::array<NdofCapsule3D, 16> pc{}, cc{}; std::size_t pn = 0, cn = 0;
    auto r0 = eval_at_t(0.0, pc, pn); r0.segment_index = s_idx;
    if (r0.verdict != CollisionVerdict::CLEAR) return r0;
    min_clr = std::min(min_clr, r0.min_clearance_mm);
    if (dur == 0.0) return {CollisionVerdict::CLEAR, "", s_idx, -1, min_clr};
    double t_prev = 0.0; std::size_t evals = 1u;
    for (std::size_t k = 1u; k <= cfg.substeps_per_segment; ++k) {
        double st_tb[16]{}; int st_dep[16]{}; std::size_t sp = 1u;
        st_tb[0] = dur * (static_cast<double>(k) / static_cast<double>(cfg.substeps_per_segment));
        while (sp > 0u) {
            const double tb = st_tb[--sp]; const int dep = st_dep[sp];
            auto rep = eval_at_t(tb, cc, cn); ++evals; rep.segment_index = s_idx;
            if (rep.verdict != CollisionVerdict::CLEAR) return rep;
            const double disp = MaxCapsuleDispMm(pc, pn, cc, cn);
            if (!std::isfinite(disp)) return {CollisionVerdict::INVALID_INPUT, "swept_step_exceeded", s_idx, -1, 0.0};
            if (disp > cfg.max_tcp_substep_mm) {
                if (dep < 10 && evals + 2u <= 1024u && sp + 2u <= 16u && (tb - t_prev) > 1.0e-12) {
                    const double tm = 0.5 * (t_prev + tb);
                    st_tb[sp] = tb; st_dep[sp++] = dep + 1; st_tb[sp] = tm; st_dep[sp++] = dep + 1; continue;
                }
                return {CollisionVerdict::INVALID_INPUT, "swept_step_exceeded", s_idx, -1, 0.0};
            }
            min_clr = std::min(min_clr, rep.min_clearance_mm);
            if (disp > 1.0e-6) { auto sw = CheckSweptTransition(pc, pn, cc, cn, scene, cfg, is_weld, min_clr); sw.segment_index = s_idx; if (sw.verdict != CollisionVerdict::CLEAR) return sw; }
            t_prev = tb; pc = cc; pn = cn;
        }
    }
    return {CollisionVerdict::CLEAR, "", s_idx, -1, min_clr};
}
}  // namespace

double SegmentToObbDistanceMm(const std::array<double, 3>& p0, const std::array<double, 3>& p1, const SceneObbInBase& obb) noexcept {
    if (!detail::BoundedPt(p0) || !detail::BoundedPt(p1) || !detail::BoundedPt(obb.center_base_mm) || !detail::ValidRot3x3(obb.rot_base_from_local)) return -1.0;
    for (std::size_t i = 0; i < 3u; ++i) if (!std::isfinite(obb.half_extents_mm[i]) || obb.half_extents_mm[i] <= 0.0 || obb.half_extents_mm[i] > detail::kMaxHalfExtMm) return -1.0;
    std::array<double, 3> a{}, d{};
    const double v0x = p0[0] - obb.center_base_mm[0], v0y = p0[1] - obb.center_base_mm[1], v0z = p0[2] - obb.center_base_mm[2];
    const double dpx = p1[0] - p0[0], dpy = p1[1] - p0[1], dpz = p1[2] - p0[2];
    for (std::size_t c = 0; c < 3u; ++c) {
        a[c] = obb.rot_base_from_local[c] * v0x + obb.rot_base_from_local[3u + c] * v0y + obb.rot_base_from_local[6u + c] * v0z;
        d[c] = obb.rot_base_from_local[c] * dpx + obb.rot_base_from_local[3u + c] * dpy + obb.rot_base_from_local[6u + c] * dpz;
    }
    std::array<double, 8> ts{}; std::size_t nt = 0; ts[nt++] = 0.0; ts[nt++] = 1.0;
    for (std::size_t i = 0; i < 3u; ++i) {
        if (std::fabs(d[i]) > 1e-12) {
            const double t_lo = (-obb.half_extents_mm[i] - a[i]) / d[i], t_hi = (obb.half_extents_mm[i] - a[i]) / d[i];
            if (std::isfinite(t_lo) && t_lo > 0.0 && t_lo < 1.0) ts[nt++] = t_lo;
            if (std::isfinite(t_hi) && t_hi > 0.0 && t_hi < 1.0) ts[nt++] = t_hi;
        }
    }
    std::sort(ts.begin(), ts.begin() + nt);
    auto eval_d2 = [&](double t) noexcept {
        double s2 = 0.0;
        for (std::size_t i = 0; i < 3u; ++i) { const double ex = std::max(0.0, std::fabs(a[i] + t * d[i]) - obb.half_extents_mm[i]); s2 += ex * ex; }
        return s2;
    };
    double best_d2 = std::min(eval_d2(0.0), eval_d2(1.0));
    for (std::size_t m = 0; m + 1u < nt; ++m) {
        const double t0 = ts[m], t1 = ts[m + 1u], tm = 0.5 * (t0 + t1);
        best_d2 = std::min({best_d2, eval_d2(t0), eval_d2(t1)});
        if (t1 - t0 <= 1e-14) continue;
        double qa = 0.0, qb = 0.0;
        for (std::size_t i = 0; i < 3u; ++i) {
            const double xm = a[i] + tm * d[i];
            if (xm > obb.half_extents_mm[i]) { qa += d[i] * d[i]; qb += d[i] * (a[i] - obb.half_extents_mm[i]); }
            else if (xm < -obb.half_extents_mm[i]) { qa += d[i] * d[i]; qb += d[i] * (a[i] + obb.half_extents_mm[i]); }
        }
        if (qa > 1e-18 && std::isfinite(qb / qa)) best_d2 = std::min(best_d2, eval_d2(std::clamp(-qb / qa, t0, t1)));
    }
    return std::isfinite(best_d2) ? std::sqrt(std::max(0.0, best_d2)) : -1.0;
}

CollisionReport CheckPoseCollisionFree(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
                                       const std::array<double, 6>& q_rad, const ValidatedSceneView& scene,
                                       uint64_t now_ns, const CollisionCheckConfig& cfg, bool allow_workpiece_proximity) noexcept {
    if (!scene.valid || !ValidCheckConfig(cfg)) return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    std::array<NdofCapsule3D, 16> caps{}; std::size_t n_caps = 0;
    if (!BuildArm6Capsules(pkg, tool, q_rad, cfg.capsule_radii, cfg.safety_margin_mm, caps, n_caps)) return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    return CheckCapsulesAgainstScene(caps, n_caps, scene, now_ns, cfg, allow_workpiece_proximity);
}

CollisionReport CheckPlansCollisionFree(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
                                        const std::vector<robotcore::trajectory::JointPtp6Plan>& plans,
                                        const std::vector<bool>& segment_is_weld, const ValidatedSceneView& scene,
                                        uint64_t now_ns, const CollisionCheckConfig& cfg) noexcept {
    if (!scene.valid || !ValidCheckConfig(cfg) || plans.empty() || (!segment_is_weld.empty() && segment_is_weld.size() != plans.size()) ||
        cfg.substeps_per_segment < 2u || cfg.substeps_per_segment > 512u)
        return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    double min_clr = 1.0e9;
    for (std::size_t s_idx = 0; s_idx < plans.size(); ++s_idx) {
        const auto& pl = plans[s_idx];
        if (!pl.valid || !std::isfinite(pl.total_duration) || pl.total_duration < 0.0) return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
        const bool is_weld = !segment_is_weld.empty() && segment_is_weld[s_idx];
        auto eval_t = [&](double t, std::array<NdofCapsule3D, 16>& caps, std::size_t& n_caps) noexcept -> CollisionReport {
            robotcore::trajectory::JointPtp6Sample smp{};
            if (robotcore::trajectory::SampleJointPtp6(pl, t, smp) != robotcore::trajectory::SampleStatus::OK ||
                !BuildArm6Capsules(pkg, tool, smp.q, cfg.capsule_radii, cfg.safety_margin_mm, caps, n_caps))
                return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
            return CheckCapsulesAgainstScene(caps, n_caps, scene, now_ns, cfg, is_weld);
        };
        const auto rep = CheckSweptContinuousSegment(pl.total_duration, s_idx, is_weld, scene, cfg, eval_t, min_clr);
        if (rep.verdict != CollisionVerdict::CLEAR) return rep;
    }
    return {CollisionVerdict::CLEAR, "", 0, -1, min_clr};
}

CollisionReport CheckStepTrajectoryCollisionFree(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
                                                 const std::vector<jobs::DiscreteStepTrajectory>& trajectories,
                                                 const std::vector<bool>& segment_is_weld, const ValidatedSceneView& scene,
                                                 uint64_t now_ns, const CollisionCheckConfig& cfg) noexcept {
    if (!scene.valid || !ValidCheckConfig(cfg) || trajectories.empty() || (!segment_is_weld.empty() && segment_is_weld.size() != trajectories.size()) ||
        cfg.substeps_per_segment < 2u || cfg.substeps_per_segment > 512u)
        return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    double min_clr = 1.0e9;
    auto in_q_lim = [&](const std::array<double, 6>& q) noexcept {
        for (std::size_t j = 0; j < 6u; ++j) {
            if (!(std::isfinite(q[j]) && std::isfinite(pkg.safety.q_min[j]) && std::isfinite(pkg.safety.q_max[j]) &&
                  pkg.safety.q_min[j] < pkg.safety.q_max[j] && q[j] >= pkg.safety.q_min[j] && q[j] <= pkg.safety.q_max[j])) return false;
        }
        return true;
    };
    for (std::size_t s_idx = 0; s_idx < trajectories.size(); ++s_idx) {
        const auto& tr = trajectories[s_idx];
        if (!tr.valid || tr.cycle_ns == 0ULL || tr.cycle_ns > 1000000000ULL || tr.q_steps.empty() || tr.q_steps.size() != tr.qd_steps.size() || !in_q_lim(tr.start_q))
            return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
        for (std::size_t k = 0; k < tr.q_steps.size(); ++k) {
            if (!in_q_lim(tr.q_steps[k])) return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
            for (double v : tr.qd_steps[k]) if (!std::isfinite(v)) return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
        }
        const bool is_weld = !segment_is_weld.empty() && segment_is_weld[s_idx];
        auto eval_idx = [&](std::size_t idx, std::array<NdofCapsule3D, 16>& caps, std::size_t& n_caps) noexcept -> CollisionReport {
            const auto& q = (idx == 0u) ? tr.start_q : tr.q_steps[idx - 1u];
            if (!BuildArm6Capsules(pkg, tool, q, cfg.capsule_radii, cfg.safety_margin_mm, caps, n_caps))
                return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
            return CheckCapsulesAgainstScene(caps, n_caps, scene, now_ns, cfg, is_weld);
        };
        std::array<NdofCapsule3D, 16> pc{}, cc{}; std::size_t pn = 0, cn = 0;
        auto r0 = eval_idx(0u, pc, pn); r0.segment_index = s_idx;
        if (r0.verdict != CollisionVerdict::CLEAR) return r0;
        min_clr = std::min(min_clr, r0.min_clearance_mm);
        const std::size_t last_idx = tr.q_steps.size(), stride = std::min<std::size_t>(16u, std::max<std::size_t>(1u, tr.q_steps.size() / cfg.substeps_per_segment));
        std::size_t prev_idx = 0u;
        for (std::size_t target = std::min(stride, last_idx);; target = std::min(target + stride, last_idx)) {
            std::size_t st_hi[32]{}, sp = 1u; st_hi[0] = target;
            while (sp > 0u) {
                const std::size_t hi = st_hi[--sp];
                auto rep = eval_idx(hi, cc, cn); rep.segment_index = s_idx;
                if (rep.verdict != CollisionVerdict::CLEAR) return rep;
                const double disp = MaxCapsuleDispMm(pc, pn, cc, cn);
                if (!std::isfinite(disp)) return {CollisionVerdict::INVALID_INPUT, "swept_step_exceeded", s_idx, -1, 0.0};
                if (disp > cfg.max_tcp_substep_mm) {
                    if (hi > prev_idx + 1u && sp + 2u <= 32u) { const std::size_t mid = prev_idx + (hi - prev_idx) / 2u; st_hi[sp++] = hi; st_hi[sp++] = mid; continue; }
                    return {CollisionVerdict::INVALID_INPUT, "swept_step_exceeded", s_idx, -1, 0.0};
                }
                min_clr = std::min(min_clr, rep.min_clearance_mm);
                if (disp > 1.0e-6) { auto sw = CheckSweptTransition(pc, pn, cc, cn, scene, cfg, is_weld, min_clr); sw.segment_index = s_idx; if (sw.verdict != CollisionVerdict::CLEAR) return sw; }
                prev_idx = hi; pc = cc; pn = cn;
            }
            if (target == last_idx) break;
        }
    }
    return {CollisionVerdict::CLEAR, "", 0, -1, min_clr};
}

CollisionReport CheckPoseCollisionFree11(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
                                         const std::array<double, 11>& q11, const ValidatedSceneView& scene,
                                         uint64_t now_ns, const CollisionCheckConfig& cfg, bool allow_workpiece_proximity) noexcept {
    if (IsLegacy6rStandardDh(pkg)) {
        return CheckPoseCollisionFree(pkg, tool, {q11[0], q11[1], q11[2], q11[3], q11[4], q11[5]}, scene, now_ns, cfg, allow_workpiece_proximity);
    }
    if (!scene.valid || !ValidCheckConfig(cfg)) return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    std::array<NdofCapsule3D, 16> caps{}; std::size_t n_caps = 0;
    if (!BuildNdofCapsules11(pkg, tool, q11, caps, n_caps, &cfg.capsule_radii, cfg.safety_margin_mm) || n_caps < 1u) return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    return CheckCapsulesAgainstScene(caps, n_caps, scene, now_ns, cfg, allow_workpiece_proximity);
}

CollisionReport CheckPlansCollisionFreeN(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
                                         const std::vector<robotcore::trajectory::JointPtpNPlan>& plans,
                                         const std::vector<bool>& segment_is_weld, const ValidatedSceneView& scene,
                                         uint64_t now_ns, const CollisionCheckConfig& cfg) noexcept {
    if (!scene.valid || !ValidCheckConfig(cfg) || plans.empty() || (!segment_is_weld.empty() && segment_is_weld.size() != plans.size()) ||
        cfg.substeps_per_segment < 2u || cfg.substeps_per_segment > 512u)
        return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    const bool legacy6 = IsLegacy6rStandardDh(pkg);
    double min_clr = 1.0e9;
    for (std::size_t s_idx = 0; s_idx < plans.size(); ++s_idx) {
        const auto& pl = plans[s_idx];
        if (!pl.valid || !std::isfinite(pl.total_duration) || pl.total_duration < 0.0) return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
        const bool is_weld = !segment_is_weld.empty() && segment_is_weld[s_idx];
        auto eval_t = [&](double t, std::array<NdofCapsule3D, 16>& caps, std::size_t& n_caps) noexcept -> CollisionReport {
            robotcore::trajectory::JointPtpNSample smp{};
            if (robotcore::trajectory::SampleJointPtpN(pl, t, smp) != robotcore::trajectory::SampleStatus::OK)
                return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
            const bool ok = legacy6
                ? (BuildCapsules(pkg, tool, {smp.q[0], smp.q[1], smp.q[2], smp.q[3], smp.q[4], smp.q[5]}, cfg.capsule_radii, caps, n_caps) && n_caps >= 2u)
                : (BuildNdofCapsules11(pkg, tool, smp.q, caps, n_caps, &cfg.capsule_radii, cfg.safety_margin_mm) && n_caps >= 1u);
            if (!ok) return {CollisionVerdict::INVALID_INPUT, "", s_idx, -1, 0.0};
            return CheckCapsulesAgainstScene(caps, n_caps, scene, now_ns, cfg, is_weld);
        };
        const auto rep = CheckSweptContinuousSegment(pl.total_duration, s_idx, is_weld, scene, cfg, eval_t, min_clr);
        if (rep.verdict != CollisionVerdict::CLEAR) return rep;
    }
    return {CollisionVerdict::CLEAR, "", 0, -1, min_clr};
}
}  // namespace robotcontroller::planning
