// Non-RT Hardened 64-Corner Pose-Envelope Verifier & Rigid Workpiece-Frame Corner World Builder (AI-TEACH-01-SH07, R3).
// D1-A: Mandatory T1 propagation (hard-locked on teaching path). D2-A: Rigid SE(3) workpiece_frame_id shift via
// BuildVerifiedTeachingWorldSnapshot keeping fixtures/clamps/tables strictly fixed with zero digest-integrity bypass.
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotcontroller::planning {
namespace detail {
bool ValidateSkillTemplateManifestFields(const SkillTemplateManifest& m, std::string& out_reason);
bool AuditSkillTemplateIrAutonomyBudgets(const exec::BurstProgramIr& ir, const AutonomyLimits& lim, std::string& out_det);
}  // namespace detail

namespace {
constexpr double kDegToRad = 3.14159265358979323846 / 180.0, kMaxBranchFlipRad = 1.8, kFrameMatchTol = 1.0e-5;
constexpr double kFixedObbTol = 1.0e-12, kShiftedCenterTolMm = 1.0e-4, kShiftedRotTol = 1.0e-6;
constexpr double kClearanceSentinelMm = 1.0e9, kT1MaxSpeedMmS = 250.0;
inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
void SetStrNoexcept(std::string* out, const char* msg) noexcept { if (out != nullptr) { try { *out = msg; } catch (...) { out->clear(); } } }
bool IsSafeCatalogIdView(std::string_view s) noexcept {
    if (s.empty() || s.size() > 128u) return false;
    for (unsigned char c : s) if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    if (s.size() == 3u || s.size() == 4u) {
        char u[4]{}; for (std::size_t i = 0u; i < s.size(); ++i) u[i] = (s[i] >= 'a' && s[i] <= 'z') ? static_cast<char>(s[i] - 32) : s[i];
        const std::string_view sv(u, s.size());
        if (s.size() == 3u && (sv == "CON" || sv == "PRN" || sv == "AUX" || sv == "NUL")) return false;
        if (s.size() == 4u && (sv.substr(0u, 3u) == "COM" || sv.substr(0u, 3u) == "LPT") && u[3] >= '1' && u[3] <= '9') return false;
    }
    return true;
}
bool IsSingularityEnabled(const robotcore::safety::SafetyConfig& sc) noexcept {
    return sc.check_singularity && sc.kinematics_configured && std::isfinite(sc.sigma_min_threshold) &&
           sc.sigma_min_threshold > 0.0 && std::isfinite(sc.jacobian_linear_scale_mm) && sc.jacobian_linear_scale_mm > 0.0;
}
std::array<double, 16> MakeSe3(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy_rad) noexcept {
    const double cr = std::cos(rpy_rad[0]), sr = std::sin(rpy_rad[0]), cp = std::cos(rpy_rad[1]), sp = std::sin(rpy_rad[1]), cy = std::cos(rpy_rad[2]), sy = std::sin(rpy_rad[2]);
    return {Cz(cy * cp), Cz(cy * sp * sr - sy * cr), Cz(cy * sp * cr + sy * sr), Cz(xyz[0]),
            Cz(sy * cp), Cz(sy * sp * sr + cy * cr), Cz(sy * sp * cr - cy * sr), Cz(xyz[1]),
            Cz(-sp), Cz(cp * sr), Cz(cp * cr), Cz(xyz[2]), 0.0, 0.0, 0.0, 1.0};
}
std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0u; r < 4u; ++r) for (std::size_t k = 0u; k < 4u; ++k) for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    for (std::size_t i = 0u; i < 12u; ++i) c[i] = Cz(c[i]);
    c[12] = c[13] = c[14] = 0.0; c[15] = 1.0; return c;
}
std::array<double, 16> ComputeCornerTransform(const std::array<double, 16>& t_nom, const AllowedPoseEnvelope& e, uint32_t mask) noexcept {
    const auto sgn = [&](uint32_t bit) noexcept { return ((mask & (1u << bit)) != 0u) ? 1.0 : -1.0; };
    return MulSe3(t_nom, MakeSe3({sgn(0u) * e.dx_max_mm, sgn(1u) * e.dy_max_mm, sgn(2u) * e.dz_max_mm},
                                 {sgn(3u) * e.droll_max_deg * kDegToRad, sgn(4u) * e.dpitch_max_deg * kDegToRad, sgn(5u) * e.dyaw_max_deg * kDegToRad}));
}
const TeachingWorldFrame* FindFrame(const TeachingWorldSnapshot& w, std::string_view fid) noexcept {
    for (const auto& fr : w.frames) if (fr.frame_id == fid) return &fr;
    return nullptr;
}
bool ResolveFrameToBase(const TeachingWorldSnapshot& w, std::string_view fid, std::array<double, 16>& out_tf) noexcept {
    std::array<double, 16> acc{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; std::string_view cur = fid;
    for (std::size_t hops = 0u; hops <= w.frames.size(); ++hops) {
        if (cur == "base") { std::array<double, 16> inv{}; double err = 1.0; if (!adapters::VerifyRigidTransformAndInverse(acc, inv, err)) return false; out_tf = acc; return true; }
        const auto* fr = FindFrame(w, cur); if (fr == nullptr) return false;
        acc = MulSe3(fr->transform_parent_to_frame, acc); cur = fr->parent_id;
    }
    return false;
}
bool IsFrameInSubtree(const TeachingWorldSnapshot& w, std::string_view fid, std::string_view root_fid) noexcept {
    std::string_view cur = fid;
    for (std::size_t hops = 0u; hops <= w.frames.size(); ++hops) {
        if (cur == root_fid) return true;
        if (cur == "base") return false;
        const auto* fr = FindFrame(w, cur); if (fr == nullptr) return false;
        cur = fr->parent_id;
    }
    return false;
}
bool ValidateWorkpieceFrameTopology(const TeachingWorldSnapshot& w, std::string_view wp_fid, const std::array<double, 16>& nom_tf,
                                    std::array<double, 16>& out_ww_tf, std::array<double, 16>& out_inv_ww,
                                    std::array<double, 16>& out_inv_bp, const char*& out_reason) noexcept {
    if (wp_fid.empty() || wp_fid == "base" || !IsSafeCatalogIdView(wp_fid)) { out_reason = "invalid_workpiece_frame_id"; return false; }
    const auto* wp_fr = FindFrame(w, wp_fid); if (wp_fr == nullptr) { out_reason = "workpiece_frame_missing_in_world"; return false; }
    if (!ResolveFrameToBase(w, wp_fid, out_ww_tf)) { out_reason = "workpiece_frame_chain_invalid"; return false; }
    std::array<double, 16> inv_nom{}, t_bp{}; double ew = 1.0, en = 1.0, ep = 1.0;
    if (!adapters::VerifyRigidTransformAndInverse(out_ww_tf, out_inv_ww, ew)) { out_reason = "world_workpiece_transform_non_rigid"; return false; }
    if (!adapters::VerifyRigidTransformAndInverse(nom_tf, inv_nom, en)) { out_reason = "non_rigid_nominal_workpiece_transform"; return false; }
    for (std::size_t k = 0u; k < 16u; ++k) if (!(std::fabs(out_ww_tf[k] - nom_tf[k]) <= kFrameMatchTol)) { out_reason = "nominal_workpiece_transform_world_mismatch"; return false; }
    if (!ResolveFrameToBase(w, wp_fr->parent_id, t_bp) || !adapters::VerifyRigidTransformAndInverse(t_bp, out_inv_bp, ep)) { out_reason = "workpiece_parent_frame_invalid"; return false; }
    for (const auto& fx : w.fixtures) if (IsFrameInSubtree(w, fx.frame_id, wp_fid)) { out_reason = "fixed_fixture_attached_to_workpiece_frame"; return false; }
    for (const auto& cl : w.clamps) if (IsFrameInSubtree(w, cl.frame_id, wp_fid)) { out_reason = "fixed_clamp_attached_to_workpiece_frame"; return false; }
    std::size_t wp_obs_in_sub = 0u, wp_obj_in_sub = 0u;
    for (const auto& obs : w.obstacles) {
        if (obs.kind != "workpiece") { if (IsFrameInSubtree(w, obs.frame_id, wp_fid)) { out_reason = "fixed_obstacle_attached_to_workpiece_frame"; return false; } }
        else { if (obs.frame_id == "base") { out_reason = "workpiece_obstacle_attached_to_base_frame"; return false; } if (IsFrameInSubtree(w, obs.frame_id, wp_fid)) ++wp_obs_in_sub; }
    }
    for (const auto& wp : w.workpieces) {
        if (wp.frame_id == "base") { out_reason = "workpiece_attached_to_base_frame"; return false; }
        if (IsFrameInSubtree(w, wp.frame_id, wp_fid)) ++wp_obj_in_sub;
    }
    if (wp_obj_in_sub == 0u || wp_obs_in_sub == 0u) { out_reason = "no_workpiece_geometry_under_workpiece_frame"; return false; }
    return true;
}
bool VerifyCornerWorldTransformInvariants(const TeachingWorldSnapshot& nom, const TeachingWorldSnapshot& cor,
                                          std::string_view wp_fid, const std::array<double, 16>& ts) noexcept {
    if (cor.obstacles.size() != nom.obstacles.size() || cor.collision_view.obstacles_base.size() != nom.obstacles.size() ||
        nom.collision_view.obstacles_base.size() != nom.obstacles.size() || cor.captured_ns != nom.captured_ns ||
        cor.snapshot_ts_ns != nom.snapshot_ts_ns || cor.revision != nom.revision || cor.calibration_revision != nom.calibration_revision ||
        cor.world_id != nom.world_id || cor.world_kind != nom.world_kind || cor.clock_domain != nom.clock_domain) return false;
    for (std::size_t i = 0u; i < nom.obstacles.size(); ++i) {
        const auto &nb = nom.collision_view.obstacles_base[i], &cb = cor.collision_view.obstacles_base[i];
        if (nb.obstacle_id != nom.obstacles[i].obstacle_id || cb.obstacle_id != nb.obstacle_id || cb.kind != nb.kind) return false;
        for (std::size_t k = 0u; k < 3u; ++k) if (!(std::fabs(cb.half_extents_mm[k] - nb.half_extents_mm[k]) <= kFixedObbTol)) return false;
        if (!IsFrameInSubtree(nom, nom.obstacles[i].frame_id, wp_fid)) {
            for (std::size_t k = 0u; k < 3u; ++k) if (!(std::fabs(cb.center_base_mm[k] - nb.center_base_mm[k]) <= kFixedObbTol)) return false;
            for (std::size_t k = 0u; k < 9u; ++k) if (!(std::fabs(cb.rot_base_from_local[k] - nb.rot_base_from_local[k]) <= kFixedObbTol)) return false;
        } else {
            for (std::size_t r = 0u; r < 3u; ++r) {
                const double ec = ts[4u * r + 3u] + ts[4u * r] * nb.center_base_mm[0] + ts[4u * r + 1u] * nb.center_base_mm[1] + ts[4u * r + 2u] * nb.center_base_mm[2];
                if (!(std::fabs(cb.center_base_mm[r] - ec) <= kShiftedCenterTolMm)) return false;
                for (std::size_t c = 0u; c < 3u; ++c) {
                    const double er = ts[4u * r] * nb.rot_base_from_local[c] + ts[4u * r + 1u] * nb.rot_base_from_local[3u + c] + ts[4u * r + 2u] * nb.rot_base_from_local[6u + c];
                    if (!(std::fabs(cb.rot_base_from_local[3u * r + c] - er) <= kShiftedRotTol)) return false;
                }
            }
        }
    }
    return true;
}

using BurstCkpts5 = std::array<std::array<double, 11>, 5>;
bool VerifyBurstBoundaryAndCheckpoints(const robotcore::config::RobotPackage& pkg, uint16_t pris_mask, const std::array<double, 11>& prev_end_q,
                                       const std::vector<exec::BurstTrajectorySamplePod>& samples, bool record_nom, std::size_t b_idx,
                                       std::vector<BurstCkpts5>& nom_ckpts, std::array<double, 11>& out_next_q, const char*& out_code, const char*& out_detail) {
    if (samples.empty()) { out_code = "EMPTY_BURST"; out_detail = "empty_burst_samples"; return false; }
    const auto& sc = pkg.safety; const int nj = sc.num_joints;
    const double dt = (sc.cycle_ns > 0ULL) ? (static_cast<double>(sc.cycle_ns) * 1.0e-9) : 0.0;
    if (!std::isfinite(dt) || dt <= 0.0) { out_code = "INVALID_CONFIG"; out_detail = "invalid_cycle_ns"; return false; }
    const auto &qf = samples.front().q_rad, &ql = samples.back().q_rad;
    for (int j = 0; j < 11; ++j) {
        const auto u = static_cast<std::size_t>(j);
        if (!std::isfinite(qf[u]) || !std::isfinite(ql[u])) { out_code = "BOUNDARY_DISCONTINUITY_FAILED"; out_detail = "non_finite_boundary_joint"; return false; }
        if (j >= nj) { if (!(std::fabs(qf[u]) <= 1.0e-9) || !(std::fabs(ql[u]) <= 1.0e-9)) { out_code = "BOUNDARY_DISCONTINUITY_FAILED"; out_detail = "inactive_tail_nonzero_at_boundary"; return false; } continue; }
        if (!std::isfinite(sc.q_min[u]) || !std::isfinite(sc.q_max[u]) || qf[u] < sc.q_min[u] - 1.0e-6 || qf[u] > sc.q_max[u] + 1.0e-6 || ql[u] < sc.q_min[u] - 1.0e-6 || ql[u] > sc.q_max[u] + 1.0e-6) {
            out_code = "BOUNDARY_DISCONTINUITY_FAILED"; out_detail = "boundary_joint_out_of_limits"; return false;
        }
        const double max_step = (std::isfinite(sc.qd_max[u]) && sc.qd_max[u] > 0.0) ? (sc.qd_max[u] * dt + 1.0e-5) : 0.0;
        if (!(std::fabs(qf[u] - prev_end_q[u]) <= max_step)) { out_code = "BOUNDARY_DISCONTINUITY_FAILED"; out_detail = "inter_burst_joint_jump_exceeds_velocity_step"; return false; }
    }
    BurstCkpts5 ckpts{}; const std::size_t n_s = samples.size();
    const std::size_t idxs[5] = {0u, (n_s - 1u) / 4u, (n_s - 1u) / 2u, ((n_s - 1u) * 3u) / 4u, n_s - 1u};
    for (std::size_t c = 0u; c < 5u; ++c) for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j); const double qv = samples[idxs[c]].q_rad[u];
        if (!std::isfinite(qv)) { out_code = "BOUNDARY_DISCONTINUITY_FAILED"; out_detail = "non_finite_checkpoint_joint"; return false; }
        ckpts[c][u] = qv;
    }
    if (record_nom) { nom_ckpts.push_back(ckpts); }
    else {
        if (b_idx >= nom_ckpts.size()) { out_code = "BRANCH_FLIP_AT_CORNER"; out_detail = "corner_burst_count_mismatch"; return false; }
        for (std::size_t c = 0u; c < 5u; ++c) for (int j = 0; j < nj; ++j) {
            const auto u = static_cast<std::size_t>(j);
            if ((pris_mask & static_cast<uint16_t>(1u << j)) == 0u && !(std::fabs(ckpts[c][u] - nom_ckpts[b_idx][c][u]) <= kMaxBranchFlipRad)) {
                out_code = "BRANCH_FLIP_AT_CORNER"; out_detail = "ik_branch_discontinuity"; return false;
            }
        }
    }
    for (int j = 0; j < 11; ++j) out_next_q[static_cast<std::size_t>(j)] = (j < nj) ? Cz(ckpts[4][static_cast<std::size_t>(j)]) : 0.0;
    return true;
}
bool HasMandatoryPassEvidence(const exec::BurstPreflightResult& pf, bool req_zones, bool req_sing) noexcept {
    if (pf.samples.empty() || !pf.evidence.has_collision_report || pf.evidence.collision.verdict != CollisionVerdict::CLEAR ||
        !pf.evidence.has_clearance || !pf.evidence.clearance_complete || pf.evidence.clearance_scope != exec::DiagnosticClearanceScope::FULL_TRAJECTORY ||
        !std::isfinite(pf.evidence.min_clearance_mm) || pf.evidence.min_clearance_mm < 0.0 || pf.evidence.min_clearance_mm >= kClearanceSentinelMm ||
        !pf.evidence.has_shield_run || pf.evidence.shield_verdict != robotcore::safety::Verdict::ACCEPT ||
        !pf.evidence.has_observed_tcp_speed || !std::isfinite(pf.max_tcp_speed_mm_s) ||
        pf.max_tcp_speed_mm_s < 0.0 || pf.max_tcp_speed_mm_s > kT1MaxSpeedMmS || !pf.is_t1_compatible) return false;
    if (req_zones && (!pf.evidence.has_zone_report || pf.evidence.zone.verdict != robotcore::safety::ZoneVerdict::CLEAR)) return false;
    return !req_sing || pf.evidence.singularity_check_enabled;
}
TeachingWorldRuntimeCheck MakeCornerWorldCheck(const TeachingWorldRuntimeCheck& b, const TeachingWorldSnapshot& cw) {
    TeachingWorldRuntimeCheck c = b; c.expected_world_sha256 = cw.world_sha256; c.expected_snapshot_sha256 = cw.snapshot_sha256; c.expected_scene_geometry_hash = cw.scene_geometry_hash; return c;
}
TeachingWorldValidationPolicy MakeCornerWorldPolicy(const TeachingWorldRuntimeCheck& chk) {
    return {chk.require_sim_phase1, chk.require_fixture, chk.require_clamp, 0.0, chk.required_object_ids};
}
bool IsRecipeBoundToWorkpieceFrameSeam(const TeachingWorldSnapshot& w, std::string_view wp_fid, std::string_view rid) noexcept {
    for (const auto& sm : w.seams) if (IsFrameInSubtree(w, sm.frame_id, wp_fid)) for (const auto& r : sm.approved_recipe_ids) if (r == rid) return true;
    return false;
}
bool HasExactSameWeldBarriers(const exec::BurstProgramIr& nom, const exec::BurstProgramIr& sh) noexcept {
    if (!sh.isr_subroutines.empty() || sh.blocks.size() != nom.blocks.size()) return false;
    for (std::size_t i = 0u; i < nom.blocks.size(); ++i) {
        const auto &a = nom.blocks[i], &b = sh.blocks[i];
        if (a.kind != b.kind) return false;
        if (a.kind == exec::IrBlockKind::WELD_BARRIER && (a.weld.op != b.weld.op || a.weld.recipe_id != b.weld.recipe_id || a.weld.has_inline_recipe != b.weld.has_inline_recipe)) return false;
        if (a.kind == exec::IrBlockKind::MOTION_BURST && a.motion_segments.size() != b.motion_segments.size()) return false;
    }
    return true;
}
exec::SourceSpanPod OffendingSpanForIrReport(const exec::BurstProgramIr& ir, const exec::RestrictedIrReport& rep) noexcept {
    if (rep.offending_block_index >= ir.blocks.size()) return {};
    const auto& blk = ir.blocks[rep.offending_block_index];
    if (blk.kind == exec::IrBlockKind::MOTION_BURST && rep.offending_segment_index < blk.motion_segments.size()) return blk.motion_segments[rep.offending_segment_index].span;
    return (blk.kind == exec::IrBlockKind::WELD_BARRIER) ? blk.weld.span : blk.span;
}
CollisionCheckConfig ToCollisionConfig(const exec::TeachingPreviewCollisionPolicy& p) noexcept {
    CollisionCheckConfig c{}; c.floor_z_mm = Cz(p.floor_z_mm); c.safety_margin_mm = Cz(p.safety_margin_mm);
    c.workpiece_torch_clearance_mm = Cz(p.workpiece_torch_clearance_mm); c.max_scene_age_ns = p.max_scene_age_ns;
    c.substeps_per_segment = p.substeps_per_segment; c.max_tcp_substep_mm = Cz(p.max_tcp_substep_mm);
    for (std::size_t i = 0u; i < 11u; ++i) c.capsule_radii.link_radii_mm[i] = Cz(p.link_radii_mm[i]);
    c.capsule_radii.link_count = p.link_count; c.capsule_radii.track_radius_mm = Cz(p.track_radius_mm);
    c.capsule_radii.flange_radius_mm = Cz(p.flange_radius_mm); c.capsule_radii.torch_radius_mm = Cz(p.torch_radius_mm); c.capsule_radii.has_explicit_radii = p.has_explicit_radii; return c;
}
jobs::ToolFrameSnapshot ToToolSnapshot(const exec::TeachingPreviewToolFrame& t) {
    jobs::ToolFrameSnapshot s{}; s.tcp_id = t.tcp_id; s.frame_id = t.frame_id;
    for (std::size_t i = 0u; i < 3u; ++i) { s.tcp_xyz_mm[i] = Cz(t.tcp_xyz_mm[i]); s.tcp_rpy_rad[i] = Cz(t.tcp_rpy_rad[i]); }
    return s;
}
void AdjustFailedBurstEvidence(exec::BurstPreflightResult& pf, std::size_t bi, std::size_t last_motion_bi, uint64_t sample_cursor,
                               bool pose_has_clr, double pose_min_clr, bool pose_has_v, double pose_max_v) noexcept {
    pf.samples.clear(); pf.evidence.total_samples_checked += sample_cursor;
    if (pf.evidence.has_failed_sample) pf.evidence.failed_sample_index += sample_cursor;
    if (pf.evidence.has_collision_report && pf.evidence.collision.verdict != CollisionVerdict::CLEAR) pf.evidence.collision.segment_index += static_cast<std::size_t>(sample_cursor);
    if (pf.evidence.has_zone_report && pf.evidence.zone.verdict != robotcore::safety::ZoneVerdict::CLEAR) pf.evidence.zone.violating_step += static_cast<std::size_t>(sample_cursor);
    if (pose_has_v && (pf.failed_stage != exec::BurstPreflightStage::P2_VELOCITY_AND_T1 || pf.evidence.has_observed_tcp_speed) && (!pf.evidence.has_observed_tcp_speed || !std::isfinite(pf.max_tcp_speed_mm_s) || pose_max_v > pf.max_tcp_speed_mm_s)) {
        pf.max_tcp_speed_mm_s = Cz(pose_max_v); pf.evidence.has_observed_tcp_speed = true;
    }
    if (bi < last_motion_bi) {
        if (pf.failed_stage != exec::BurstPreflightStage::P4_COLLISION) {
            pf.evidence.has_collision_report = false; pf.evidence.has_clearance = false; pf.evidence.clearance_complete = false; pf.evidence.clearance_scope = exec::DiagnosticClearanceScope::NOT_COMPUTED;
        }
        if (pf.failed_stage != exec::BurstPreflightStage::P5_WORKSPACE_ZONES) pf.evidence.has_zone_report = false;
    } else if (pf.failed_stage != exec::BurstPreflightStage::P4_COLLISION && pose_has_clr && pf.evidence.has_clearance && std::isfinite(pf.evidence.min_clearance_mm)) {
        pf.evidence.min_clearance_mm = Cz(std::min(pose_min_clr, pf.evidence.min_clearance_mm)); pf.evidence.collision.min_clearance_mm = pf.evidence.min_clearance_mm;
    }
}
}  // namespace

bool BuildShiftedTeachingCornerWorld(const TeachingWorldSnapshot& nominal_world, std::string_view workpiece_frame_id,
                                     const std::array<double, 16>& nominal_T_base_workpiece, const std::array<double, 16>& corner_T_base_workpiece,
                                     const TeachingWorldValidationPolicy& policy, TeachingWorldHandle& out_corner_world, std::string* out_detail) noexcept {
    try {
        auto fail = [&](const char* msg) { out_corner_world.reset(); SetStrNoexcept(out_detail, msg); return false; };
        if (!VerifyTeachingWorldDigestIntegrity(nominal_world)) return fail("nominal_world_digest_integrity_failed");
        std::array<double, 16> inv_cor{}, world_wp_tf{}, inv_world_wp{}, inv_base_parent{}, inv_local{}; double err_c = 1.0, err_l = 1.0; const char* topo_err = nullptr;
        if (!adapters::VerifyRigidTransformAndInverse(corner_T_base_workpiece, inv_cor, err_c)) return fail("non_rigid_corner_workpiece_transform");
        if (!ValidateWorkpieceFrameTopology(nominal_world, workpiece_frame_id, nominal_T_base_workpiece, world_wp_tf, inv_world_wp, inv_base_parent, topo_err))
            return fail(topo_err != nullptr ? topo_err : "invalid_workpiece_frame_topology");
        const auto t_local_corner = MulSe3(inv_base_parent, corner_T_base_workpiece);
        if (!adapters::VerifyRigidTransformAndInverse(t_local_corner, inv_local, err_l)) return fail("corner_local_transform_non_rigid");
        auto doc = nlohmann::json::parse(nominal_world.canonical_world_json, nullptr, false);
        if (doc.is_discarded() || !doc.is_object() || !doc.contains("snapshot") || !doc["snapshot"].is_object() ||
            !doc["snapshot"].contains("frames") || !doc["snapshot"]["frames"].is_array()) return fail("corrupt_nominal_canonical_world_json");
        std::size_t replaced = 0u;
        for (auto& fj : doc["snapshot"]["frames"]) {
            if (fj.is_object() && fj.contains("frame_id") && fj["frame_id"].is_string() && fj["frame_id"].get<std::string>() == workpiece_frame_id) {
                nlohmann::json arr = nlohmann::json::array(); for (double v : t_local_corner) arr.push_back(Cz(v));
                fj["transform_parent_to_frame"] = std::move(arr); ++replaced;
            }
        }
        if (replaced != 1u) return fail("workpiece_frame_not_unique_in_canonical_world");
        const std::string corner_json = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        TeachingWorldHandle built{}; std::string bdet;
        const auto bst = BuildVerifiedTeachingWorldSnapshot(corner_json, nominal_world.captured_ns, policy, built, &bdet);
        if (bst != TeachingWorldStatus::OK || built == nullptr) { out_corner_world.reset(); if (out_detail != nullptr) *out_detail = bdet.empty() ? ToString(bst) : bdet; return false; }
        if (!VerifyTeachingWorldDigestIntegrity(*built)) return fail("corner_world_digest_integrity_failed");
        if (!VerifyCornerWorldTransformInvariants(nominal_world, *built, workpiece_frame_id, MulSe3(corner_T_base_workpiece, inv_world_wp))) return fail("corner_world_transform_invariant_violation");
        out_corner_world = std::move(built); if (out_detail != nullptr) out_detail->clear(); return true;
    } catch (...) { out_corner_world.reset(); SetStrNoexcept(out_detail, "internal_corner_world_exception"); return false; }
}

TemplateGateStatus VerifyTemplateEnvelopeOffline(const EnvelopeVerificationContext& ctx, const SkillTemplateManifest& manifest, EnvelopeVerificationReport& out_report) {
    out_report = {};
    auto fail = [&](TemplateGateStatus st, const char* code, const std::string& det, int32_t corner = -1, exec::BurstPreflightStage stg = exec::BurstPreflightStage::NONE) {
        out_report.status = st; out_report.all_clear = false; out_report.failed_corner_index = corner;
        out_report.failed_stage = stg; out_report.diagnostic_code = code; out_report.detail = det; return st;
    };
    if (ctx.scene_requirement != exec::SceneRequirement::LEGACY_OPTIONAL && ctx.scene_requirement != exec::SceneRequirement::REQUIRED_VERIFIED_WORLD)
        return fail(TemplateGateStatus::INVALID_ARGUMENT, "INVALID_SCENE_REQUIREMENT", "unknown_scene_requirement_policy", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
    if (ctx.scene_requirement == exec::SceneRequirement::LEGACY_OPTIONAL && ctx.verified_world != nullptr)
        return fail(TemplateGateStatus::INVALID_ARGUMENT, "INVALID_SCENE_REQUIREMENT", "verified_world_requires_required_scene_policy", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
    const bool req_world = (ctx.scene_requirement == exec::SceneRequirement::REQUIRED_VERIFIED_WORLD);
    if (req_world && !ctx.is_t1_mode) return fail(TemplateGateStatus::INVALID_ARGUMENT, "T1_MODE_REQUIRED", "t1_mode_required_for_verified_world_envelope", -1, exec::BurstPreflightStage::P2_VELOCITY_AND_T1);
    if (!IsSupportedControllerPackage(ctx.pkg)) return fail(TemplateGateStatus::INVALID_ARGUMENT, "INVALID_ROBOT_PKG", "unsupported_package");
    if (!ctx.payload_verified) return fail(TemplateGateStatus::PAYLOAD_UNVERIFIED, "PAYLOAD_UNVERIFIED", "payload_verified_must_be_true");
    std::string m_err, canon_sf, sf_sha, bud_err;
    if (!detail::ValidateSkillTemplateManifestFields(manifest, m_err)) return fail(TemplateGateStatus::INVALID_ARGUMENT, "INVALID_MANIFEST", m_err);
    if (!CanonicalizeSkillFlowJson(manifest.skill_flow_json, canon_sf, sf_sha)) return fail(TemplateGateStatus::COMPILE_FAILED, "INVALID_SKILL_FLOW_JSON", "cannot_canonicalize_skill_flow");
    if (!manifest.skill_flow_canonical_sha256.empty() && manifest.skill_flow_canonical_sha256 != sf_sha) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "SKILL_FLOW_HASH_MISMATCH", "skill_flow_sha256_mismatch");
    exec::BurstProgramIr nom_ir{}; exec::CompileDiagnostic cdiag{};
    if (exec::CompileSkillFlowToBurstIr(canon_sf, nom_ir, &cdiag) != exec::CompileStatus::OK) return fail(TemplateGateStatus::COMPILE_FAILED, cdiag.code.c_str(), cdiag.message);
    if (!detail::AuditSkillTemplateIrAutonomyBudgets(nom_ir, manifest.autonomy_limits, bud_err)) return fail(TemplateGateStatus::INVALID_ARGUMENT, "BUDGET_EXCEEDED", bud_err);
    std::array<double, 16> inv_nom{}; double se3_err = 0.0;
    if (!adapters::VerifyRigidTransformAndInverse(ctx.nominal_T_base_workpiece, inv_nom, se3_err)) return fail(TemplateGateStatus::INVALID_ARGUMENT, "INVALID_NOMINAL_SE3", "nominal_T_base_workpiece_not_se3");

    if (req_world) {
        if (const auto wst = VerifyTeachingWorldHandle(ctx.verified_world, ctx.world_check); wst != TeachingWorldStatus::OK)
            return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, ToString(wst), "verified_world_rejected", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
        if (ctx.optional_scene != nullptr && ctx.optional_scene != &ctx.verified_world->collision_view)
            return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "WORLD_GEOMETRY_MISMATCH", "conflicting_optional_scene_pointer", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
        if (!VerifyTeachingWorldDigestIntegrity(*ctx.verified_world))
            return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "WORLD_GEOMETRY_MISMATCH", "world_digest_integrity_failed", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
        std::array<double, 16> ww_tf{}, inv_ww{}, inv_bp{}; const char* topo_err = nullptr;
        if (!ValidateWorkpieceFrameTopology(*ctx.verified_world, manifest.workpiece_frame_id, ctx.nominal_T_base_workpiece, ww_tf, inv_ww, inv_bp, topo_err))
            return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "WORLD_GEOMETRY_MISMATCH", topo_err != nullptr ? topo_err : "invalid_workpiece_frame_topology", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
    }

    const uint16_t pris_mask = ComputeJointKindMask11(ctx.pkg);
    const auto corner_wpol = req_world ? MakeCornerWorldPolicy(ctx.world_check) : TeachingWorldValidationPolicy{};
    std::vector<BurstCkpts5> nom_burst_ckpts; nom_burst_ckpts.reserve(nom_ir.blocks.size());
    auto eval_blocks = [&](const std::vector<exec::IrBlock>& blks, const TeachingWorldHandle& active_world,
                           const TeachingWorldRuntimeCheck& active_wchk, int32_t corner_idx, bool record_nom, std::size_t& b_idx) -> TemplateGateStatus {
        std::array<double, 11> cur_q = ctx.start_q11;
        for (const auto& blk : blks) {
            if (blk.kind != exec::IrBlockKind::MOTION_BURST) continue;
            exec::BurstPreflightContext pctx{ctx.pkg, ctx.active_tool, cur_q, req_world ? true : ctx.is_t1_mode,
                ctx.payload_velocity_scale, ctx.payload_accel_jerk_scale, ctx.submit_rules, req_world ? nullptr : ctx.optional_scene,
                req_world ? 0ULL : ctx.now_ns, ctx.col_cfg, ctx.optional_zones, nullptr,
                req_world ? exec::SceneRequirement::REQUIRED_VERIFIED_WORLD : exec::SceneRequirement::LEGACY_OPTIONAL,
                req_world ? active_world : TeachingWorldHandle{}, req_world ? active_wchk : TeachingWorldRuntimeCheck{}};
            exec::BurstPreflightResult pf{};
            if (exec::RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) != exec::BurstPreflightStatus::OK)
                return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, pf.diagnostic_code.c_str(), pf.detail, corner_idx, pf.failed_stage);
            if (req_world && !HasMandatoryPassEvidence(pf, ctx.optional_zones != nullptr, IsSingularityEnabled(ctx.pkg.safety)))
                return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "INCOMPLETE_VERIFICATION_EVIDENCE", "verified_world_burst_missing_mandatory_evidence", corner_idx, exec::BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN);
            const char *chk_code = nullptr, *chk_det = nullptr; std::array<double, 11> next_q{};
            if (!VerifyBurstBoundaryAndCheckpoints(ctx.pkg, pris_mask, cur_q, pf.samples, record_nom, b_idx, nom_burst_ckpts, next_q, chk_code, chk_det))
                return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, chk_code, chk_det, corner_idx, exec::BurstPreflightStage::P1_IK_AND_WEAVE);
            cur_q = next_q; ++b_idx;
        }
        return TemplateGateStatus::OK;
    };
    auto eval_ir = [&](const exec::BurstProgramIr& ir, const TeachingWorldHandle& active_world, const TeachingWorldRuntimeCheck& active_wchk, int32_t corner_idx, bool record_nom) -> TemplateGateStatus {
        std::size_t b_idx = 0u;
        if (const auto st = eval_blocks(ir.blocks, active_world, active_wchk, corner_idx, record_nom, b_idx); st != TemplateGateStatus::OK) return st;
        for (const auto& sub : ir.isr_subroutines) if (const auto st = eval_blocks(sub.blocks, active_world, active_wchk, corner_idx, record_nom, b_idx); st != TemplateGateStatus::OK) return st;
        return TemplateGateStatus::OK;
    };

    if (const auto nst = eval_ir(nom_ir, ctx.verified_world, ctx.world_check, -1, true); nst != TemplateGateStatus::OK) return nst;
    out_report.nominal_checked = true;
    for (uint32_t mask = 0u; mask < 64u; ++mask) {
        const auto t_corner = ComputeCornerTransform(ctx.nominal_T_base_workpiece, manifest.allowed_pose_envelope, mask);
        exec::BurstProgramIr shifted_ir{};
        if (!ApplyWorkpiecePoseShiftToIr(nom_ir, ctx.pkg, ctx.active_tool, ctx.nominal_T_base_workpiece, t_corner, shifted_ir))
            return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "CORNER_SHIFT_FAILED", "pose_shift_failed", static_cast<int32_t>(mask), exec::BurstPreflightStage::P1_IK_AND_WEAVE);
        TeachingWorldHandle corner_world{}; TeachingWorldRuntimeCheck corner_wchk{};
        if (req_world) {
            std::string cw_det;
            if (!BuildShiftedTeachingCornerWorld(*ctx.verified_world, manifest.workpiece_frame_id, ctx.nominal_T_base_workpiece, t_corner, corner_wpol, corner_world, &cw_det))
                return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "CORNER_WORLD_SHIFT_FAILED", cw_det, static_cast<int32_t>(mask), exec::BurstPreflightStage::WORLD_VALIDATION);
            corner_wchk = MakeCornerWorldCheck(ctx.world_check, *corner_world);
        }
        if (const auto cst = eval_ir(shifted_ir, corner_world, corner_wchk, static_cast<int32_t>(mask), false); cst != TemplateGateStatus::OK) return cst;
        out_report.corners_checked = mask + 1u;
    }
    if (req_world && !VerifyTeachingWorldDigestIntegrity(*ctx.verified_world))
        return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "WORLD_GEOMETRY_MISMATCH", "post_sweep_world_integrity_failed", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
    out_report.status = TemplateGateStatus::OK; out_report.all_clear = true; out_report.failed_corner_index = -1; out_report.diagnostic_code = "OK";
    return TemplateGateStatus::OK;
}

TemplateGateStatus VerifyTeachingEnvelopeOffline(const std::shared_ptr<const exec::TeachingPreviewContext>& ctx, const exec::BurstProgramIr& nominal_ir,
                                                 const std::vector<exec::SemanticSourceMapEntry>* optional_source_map, TeachingEnvelopeReport& out_report,
                                                 exec::BurstPreflightResult* out_preflight) noexcept {
    try {
        out_report = {}; if (out_preflight != nullptr) *out_preflight = {};
        auto fail = [&](TemplateGateStatus st, const char* code, const std::string& det, int32_t corner, exec::BurstPreflightStage stg,
                        exec::SourceSpanPod sp = {}, exec::BurstPreflightStatus pf_st = exec::BurstPreflightStatus::INVALID_CONFIG,
                        TeachingWorldStatus wst = TeachingWorldStatus::OK, const exec::BurstPreflightResult* pf_in = nullptr) {
            out_report.base.status = st; out_report.base.all_clear = false; out_report.base.failed_corner_index = corner;
            out_report.base.failed_stage = stg; out_report.base.diagnostic_code = code; out_report.base.detail = det; out_report.offending_span = sp;
            out_report.has_min_clearance = false; out_report.min_clearance_mm = 0.0; out_report.has_max_tcp_speed = false; out_report.max_tcp_speed_mm_s = 0.0;
            out_report.nominal_samples = 0u; out_report.verified_recipe_ids.clear();
            if (out_preflight != nullptr) {
                if (pf_in != nullptr) { *out_preflight = *pf_in; out_preflight->samples.clear(); }
                else {
                    *out_preflight = {}; out_preflight->status = pf_st;
                    out_preflight->failed_stage = (stg == exec::BurstPreflightStage::NONE) ? exec::BurstPreflightStage::P1_IK_AND_WEAVE : stg;
                    out_preflight->offending_span = sp; out_preflight->diagnostic_code = code; out_preflight->detail = det; out_preflight->world_status = wst;
                    if (ctx != nullptr) { out_preflight->evidence.singularity_check_enabled = IsSingularityEnabled(ctx->package.safety); out_preflight->evidence.zones_configured = true; }
                }
            }
            return st;
        };

        if (ctx == nullptr) return fail(TemplateGateStatus::INVALID_ARGUMENT, "INVALID_CONTEXT", "null_preview_context", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
        std::string int_det;
        if (!exec::VerifyTeachingPreviewContextIntegrity(*ctx, &int_det)) return fail(TemplateGateStatus::INVALID_ARGUMENT, "PREVIEW_CONTEXT_INVALID", int_det, -1, exec::BurstPreflightStage::WORLD_VALIDATION);
        if (!VerifyTeachingWorldDigestIntegrity(*ctx->world)) return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "WORLD_GEOMETRY_MISMATCH", "world_deep_digest_failed", -1, exec::BurstPreflightStage::WORLD_VALIDATION, {}, exec::BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH);
        if (!VerifyTeachingSkillCatalogIntegrity(*ctx->catalog) || !VerifyTeachingApprovedAssetsIntegrity(*ctx->assets) || VerifyWorldAssetBindings(*ctx->world, *ctx->assets) != TeachingCatalogStatus::OK) return fail(TemplateGateStatus::INVALID_ARGUMENT, "CATALOG_OR_ASSETS_INVALID", "catalog_or_assets_deep_digest_failed", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
        const TeachingWorldRuntimeCheck nom_wchk{true, ctx->pins.require_fixture, ctx->pins.require_clamp, ctx->now_monotonic_ns, ctx->max_world_age_ns, ctx->world->revision, ctx->world->calibration_revision, ctx->world->world_id, ctx->world->world_sha256, ctx->world->snapshot_sha256, ctx->world->scene_geometry_hash, ctx->pins.required_object_ids};
        if (const auto wst = VerifyTeachingWorldHandle(ctx->world, nom_wchk); wst != TeachingWorldStatus::OK) return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, ToString(wst), "world_runtime_check_failed", -1, exec::BurstPreflightStage::WORLD_VALIDATION, {}, exec::BurstPreflightStatus::WORLD_REJECTED, wst);
        std::array<double, 16> ww_tf{}, inv_ww{}, inv_bp{}; const char* topo_err = nullptr;
        if (!ValidateWorkpieceFrameTopology(*ctx->world, ctx->pins.workpiece_frame_id, ctx->nominal_T_base_workpiece, ww_tf, inv_ww, inv_bp, topo_err)) return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "WORLD_GEOMETRY_MISMATCH", topo_err != nullptr ? topo_err : "invalid_workpiece_frame_topology", -1, exec::BurstPreflightStage::WORLD_VALIDATION, {}, exec::BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH);
        exec::RestrictedIrReport nom_ir_rep{};
        if (exec::ValidateTeachingRestrictedIr(nominal_ir, *ctx, optional_source_map, nom_ir_rep) != exec::RestrictedIrStatus::OK) return fail(TemplateGateStatus::INVALID_ARGUMENT, nom_ir_rep.diagnostic_code.c_str(), nom_ir_rep.detail, -1, exec::BurstPreflightStage::P1_IK_AND_WEAVE, OffendingSpanForIrReport(nominal_ir, nom_ir_rep));
        for (const auto& blk : nominal_ir.blocks) if (blk.kind == exec::IrBlockKind::WELD_BARRIER && !IsRecipeBoundToWorkpieceFrameSeam(*ctx->world, ctx->pins.workpiece_frame_id, blk.weld.recipe_id)) return fail(TemplateGateStatus::INVALID_ARGUMENT, "UNAPPROVED_WELD_RECIPE", "recipe_not_bound_to_workpiece_frame_seam", -1, exec::BurstPreflightStage::P1_IK_AND_WEAVE, blk.weld.span);

        const auto tool_snap = ToToolSnapshot(ctx->tool); const auto col_cfg = ToCollisionConfig(ctx->collision_policy);
        const uint16_t pris_mask = ComputeJointKindMask11(ctx->package);
        const AllowedPoseEnvelope env{ctx->envelope.dx_max_mm, ctx->envelope.dy_max_mm, ctx->envelope.dz_max_mm, ctx->envelope.droll_max_deg, ctx->envelope.dpitch_max_deg, ctx->envelope.dyaw_max_deg};
        const auto corner_wpol = MakeCornerWorldPolicy(nom_wchk);
        std::size_t last_motion_bi = 0u, nom_burst_count = 0u;
        for (std::size_t bi = 0u; bi < nominal_ir.blocks.size(); ++bi) if (nominal_ir.blocks[bi].kind == exec::IrBlockKind::MOTION_BURST) last_motion_bi = bi;

        std::vector<BurstCkpts5> nom_burst_ckpts; nom_burst_ckpts.reserve(nominal_ir.blocks.size()); std::vector<exec::BurstTrajectorySamplePod> nom_all_samples;
        double worst_min_clr = std::numeric_limits<double>::infinity(), worst_max_v = 0.0; bool worst_has_clr = false, worst_has_v = false;
        auto eval_pose = [&](const exec::BurstProgramIr& ir, const TeachingWorldHandle& active_world, const TeachingWorldRuntimeCheck& active_wchk, int32_t corner_idx, bool record_nom) -> TemplateGateStatus {
            std::array<double, 11> cur_q = ctx->start_q11; std::size_t b_idx = 0u; uint64_t sample_cursor = 0ULL;
            double pose_min_clr = std::numeric_limits<double>::infinity(), pose_max_v = 0.0; bool pose_has_clr = false, pose_has_v = false;
            for (std::size_t bi = 0u; bi < ir.blocks.size(); ++bi) {
                const auto& blk = ir.blocks[bi];
                if (blk.kind == exec::IrBlockKind::WELD_BARRIER) continue;
                if (blk.kind != exec::IrBlockKind::MOTION_BURST) return fail(TemplateGateStatus::INVALID_ARGUMENT, "INVALID_IR_BLOCK_KIND", "unsupported_ir_block_kind", corner_idx, exec::BurstPreflightStage::P1_IK_AND_WEAVE);
                exec::BurstPreflightContext pctx{ctx->package, tool_snap, cur_q, true, ctx->payload_velocity_scale, ctx->payload_accel_jerk_scale,
                    ctx->submit_rules.empty() ? nullptr : &ctx->submit_rules, nullptr, 0ULL, col_cfg, &ctx->zones, nullptr,
                    exec::SceneRequirement::REQUIRED_VERIFIED_WORLD, active_world, active_wchk};
                exec::BurstPreflightResult pf{};
                if (exec::RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) != exec::BurstPreflightStatus::OK) {
                    AdjustFailedBurstEvidence(pf, bi, last_motion_bi, sample_cursor, pose_has_clr, pose_min_clr, pose_has_v, pose_max_v);
                    return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, pf.diagnostic_code.c_str(), pf.detail, corner_idx, pf.failed_stage, pf.offending_span, pf.status, pf.world_status, &pf);
                }
                if (!HasMandatoryPassEvidence(pf, true, true))
                    return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "INCOMPLETE_VERIFICATION_EVIDENCE", "teaching_envelope_burst_missing_mandatory_evidence", corner_idx, exec::BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN, blk.motion_segments.front().span);
                const char *chk_code = nullptr, *chk_det = nullptr; std::array<double, 11> next_q{};
                if (!VerifyBurstBoundaryAndCheckpoints(ctx->package, pris_mask, cur_q, pf.samples, record_nom, b_idx, nom_burst_ckpts, next_q, chk_code, chk_det))
                    return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, chk_code, chk_det, corner_idx, exec::BurstPreflightStage::P1_IK_AND_WEAVE, blk.motion_segments.front().span, exec::BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS);
                pose_min_clr = pose_has_clr ? std::min(pose_min_clr, pf.evidence.min_clearance_mm) : pf.evidence.min_clearance_mm; pose_has_clr = true;
                pose_max_v = pose_has_v ? std::max(pose_max_v, pf.max_tcp_speed_mm_s) : pf.max_tcp_speed_mm_s; pose_has_v = true;
                if (record_nom && out_preflight != nullptr) nom_all_samples.insert(nom_all_samples.end(), pf.samples.begin(), pf.samples.end());
                sample_cursor += static_cast<uint64_t>(pf.samples.size()); cur_q = next_q; ++b_idx;
            }
            if (b_idx == 0u || !pose_has_clr || !pose_has_v) return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "EMPTY_BURST", "pose_had_no_motion_bursts", corner_idx, exec::BurstPreflightStage::P1_IK_AND_WEAVE);
            worst_min_clr = worst_has_clr ? std::min(worst_min_clr, pose_min_clr) : pose_min_clr; worst_has_clr = true;
            worst_max_v = worst_has_v ? std::max(worst_max_v, pose_max_v) : pose_max_v; worst_has_v = true;
            if (record_nom) { nom_burst_count = b_idx; out_report.nominal_samples = static_cast<std::size_t>(sample_cursor); }
            return TemplateGateStatus::OK;
        };

        if (const auto nst = eval_pose(nominal_ir, ctx->world, nom_wchk, -1, true); nst != TemplateGateStatus::OK) return nst;
        out_report.base.nominal_checked = true; out_report.nominal_bursts = nom_burst_count;
        for (uint32_t mask = 0u; mask < 64u; ++mask) {
            const auto t_corner = ComputeCornerTransform(ctx->nominal_T_base_workpiece, env, mask);
            exec::BurstProgramIr shifted_ir{};
            if (!ApplyWorkpiecePoseShiftToIr(nominal_ir, ctx->package, tool_snap, ctx->nominal_T_base_workpiece, t_corner, shifted_ir))
                return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "CORNER_SHIFT_FAILED", "pose_shift_failed", static_cast<int32_t>(mask), exec::BurstPreflightStage::P1_IK_AND_WEAVE);
            exec::RestrictedIrReport cir{};
            if (!HasExactSameWeldBarriers(nominal_ir, shifted_ir) || exec::ValidateTeachingRestrictedIr(shifted_ir, *ctx, optional_source_map, cir) != exec::RestrictedIrStatus::OK)
                return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, cir.diagnostic_code.empty() ? "CORNER_IR_INVALID" : cir.diagnostic_code.c_str(),
                            cir.detail.empty() ? "shifted_corner_ir_failed_restricted_validation" : cir.detail, static_cast<int32_t>(mask), exec::BurstPreflightStage::P1_IK_AND_WEAVE,
                            cir.diagnostic_code.empty() ? exec::SourceSpanPod{} : OffendingSpanForIrReport(shifted_ir, cir));
            TeachingWorldHandle corner_world{}; std::string cw_det;
            if (!BuildShiftedTeachingCornerWorld(*ctx->world, ctx->pins.workpiece_frame_id, ctx->nominal_T_base_workpiece, t_corner, corner_wpol, corner_world, &cw_det))
                return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "CORNER_WORLD_SHIFT_FAILED", cw_det, static_cast<int32_t>(mask), exec::BurstPreflightStage::WORLD_VALIDATION, {}, exec::BurstPreflightStatus::WORLD_REJECTED, TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH);
            if (const auto cst = eval_pose(shifted_ir, corner_world, MakeCornerWorldCheck(nom_wchk, *corner_world), static_cast<int32_t>(mask), false); cst != TemplateGateStatus::OK) return cst;
            out_report.base.corners_checked = mask + 1u;
        }

        if (!exec::VerifyTeachingPreviewContextIntegrity(*ctx, &int_det) || !VerifyTeachingWorldDigestIntegrity(*ctx->world)) return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "PREVIEW_CONTEXT_INVALID", "post_sweep_context_integrity_failed", -1, exec::BurstPreflightStage::WORLD_VALIDATION);
        if (!worst_has_clr || !std::isfinite(worst_min_clr) || worst_min_clr < 0.0 || worst_min_clr >= kClearanceSentinelMm || !worst_has_v || !std::isfinite(worst_max_v) || worst_max_v < 0.0 || worst_max_v > kT1MaxSpeedMmS) return fail(TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED, "INCOMPLETE_VERIFICATION_EVIDENCE", "incomplete_aggregate_envelope_evidence", -1, exec::BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN);
        out_report.base = {TemplateGateStatus::OK, true, true, 64u, -1, exec::BurstPreflightStage::NONE, "OK", ""};
        out_report.has_min_clearance = true; out_report.min_clearance_mm = Cz(worst_min_clr); out_report.has_max_tcp_speed = true; out_report.max_tcp_speed_mm_s = Cz(worst_max_v);
        out_report.verified_recipe_ids = std::move(nom_ir_rep.resolved_recipe_ids);
        if (out_preflight != nullptr) {
            exec::BurstPreflightResult agg{};
            agg.status = exec::BurstPreflightStatus::OK; agg.failed_stage = exec::BurstPreflightStage::NONE; agg.diagnostic_code = "OK";
            agg.max_tcp_speed_mm_s = Cz(worst_max_v); agg.is_t1_compatible = true; agg.samples = std::move(nom_all_samples);
            agg.evidence.has_collision_report = true; agg.evidence.collision = {CollisionVerdict::CLEAR, "", 0u, -1, Cz(worst_min_clr)};
            agg.evidence.has_clearance = true; agg.evidence.min_clearance_mm = Cz(worst_min_clr); agg.evidence.clearance_complete = true;
            agg.evidence.clearance_scope = exec::DiagnosticClearanceScope::FULL_TRAJECTORY; agg.evidence.zones_configured = true;
            agg.evidence.has_zone_report = true; agg.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
            agg.evidence.has_shield_run = true; agg.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT;
            agg.evidence.singularity_check_enabled = true; agg.evidence.has_observed_tcp_speed = true;
            agg.evidence.total_samples_checked = static_cast<uint64_t>(out_report.nominal_samples);
            *out_preflight = std::move(agg);
        }
        return TemplateGateStatus::OK;
    } catch (...) {
        out_report = {}; out_report.base.status = TemplateGateStatus::INVALID_ARGUMENT; out_report.base.failed_stage = exec::BurstPreflightStage::WORLD_VALIDATION;
        SetStrNoexcept(&out_report.base.diagnostic_code, "INTERNAL_ERROR"); SetStrNoexcept(&out_report.base.detail, "internal_teaching_envelope_verifier_exception");
        if (out_preflight != nullptr) {
            try { *out_preflight = {}; out_preflight->failed_stage = exec::BurstPreflightStage::WORLD_VALIDATION; } catch (...) {}
            SetStrNoexcept(&out_preflight->diagnostic_code, "INTERNAL_ERROR"); SetStrNoexcept(&out_preflight->detail, "internal_teaching_envelope_verifier_exception");
        }
        return TemplateGateStatus::INVALID_ARGUMENT;
    }
}
}  // namespace robotcontroller::planning
