// Non-RT hardware-isolated async TeachingPreviewWorker (1 thread/workcell, bounded queue, cooperative cancel) (AI-TEACH-01-CF07B, R3).
#include "robotcontroller/exec/TeachingPreviewWorker.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <thread>
#include <utility>
namespace robotcontroller::exec {
namespace detail {
bool IsSafeTeachingPreviewOpId(std::string_view s) noexcept;
TeachingPreviewArtifactHandle BuildNonPassPreviewArtifact(std::string_view op_id, const TeachingPreviewContext* ctx, TeachingPreviewOutcome oc, std::string_view stage, std::string_view code, std::string_view det, std::string_view sem_sha, std::string_view nat_sha, std::string_view draft_sha, const planning::TeachingExecutionPins* pins, const TeachingPreviewEnvelopeStats* env, const BurstPreflightResult* pf, const std::vector<SemanticSourceMapEntry>* smap, bool allow_rep) noexcept;
TeachingPreviewArtifactHandle BuildPassPreviewArtifact(std::string_view op_id, const TeachingPreviewContext& ctx, const LoweredTeachingProgram& prog, const BurstPreflightResult& agg, const planning::TeachingEnvelopeReport& env_rep, const std::vector<TeachingSimulationTimelineMarker>& markers, const planning::TeachingCalibrationHashInput* opt_calib, const planning::TeachingVerificationPolicyExtras& pex, const planning::TeachingExecutionPins& pre_pins, const planning::TeachingExecutionPins* opt_exp_pins) noexcept;
}  // namespace detail
namespace {
constexpr double kDegToRad = 3.14159265358979323846 / 180.0, kMaxBranchFlipRad = 1.8, kClearanceSentinelMm = 1.0e9, kIsoT1LimitMmS = 250.0;
inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
void SetStr(std::string* out, const char* msg) noexcept { if (out != nullptr) { try { *out = msg; } catch (...) { out->clear(); } } }
std::array<double, 16> ComputeCornerTf(const std::array<double, 16>& nom, const TeachingPreviewPoseEnvelope& e, uint32_t mask) noexcept {
    const auto sgn = [&](uint32_t b) noexcept { return ((mask & (1u << b)) != 0u) ? 1.0 : -1.0; };
    const double r = sgn(3u) * e.droll_max_deg * kDegToRad, p = sgn(4u) * e.dpitch_max_deg * kDegToRad, y = sgn(5u) * e.dyaw_max_deg * kDegToRad;
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    const std::array<double, 16> d{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sgn(0u) * e.dx_max_mm, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, sgn(1u) * e.dy_max_mm, -sp, cp * sr, cp * cr, sgn(2u) * e.dz_max_mm, 0, 0, 0, 1};
    std::array<double, 16> c{}; for (std::size_t i = 0u; i < 4u; ++i) for (std::size_t k = 0u; k < 4u; ++k) for (std::size_t j = 0u; j < 4u; ++j) c[i * 4u + j] += nom[i * 4u + k] * d[k * 4u + j];
    for (std::size_t i = 0u; i < 12u; ++i) c[i] = Cz(c[i]);
    return c[12] = c[13] = c[14] = 0.0, c[15] = 1.0, c;
}
planning::CollisionCheckConfig ToColCfg(const TeachingPreviewCollisionPolicy& p) noexcept {
    planning::CollisionCheckConfig c{}; c.floor_z_mm = Cz(p.floor_z_mm); c.safety_margin_mm = Cz(p.safety_margin_mm); c.workpiece_torch_clearance_mm = Cz(p.workpiece_torch_clearance_mm); c.max_scene_age_ns = p.max_scene_age_ns; c.substeps_per_segment = p.substeps_per_segment; c.max_tcp_substep_mm = Cz(p.max_tcp_substep_mm);
    for (std::size_t i = 0u; i < 11u; ++i) c.capsule_radii.link_radii_mm[i] = Cz(p.link_radii_mm[i]);
    c.capsule_radii.link_count = p.link_count; c.capsule_radii.track_radius_mm = Cz(p.track_radius_mm); c.capsule_radii.flange_radius_mm = Cz(p.flange_radius_mm); c.capsule_radii.torch_radius_mm = Cz(p.torch_radius_mm); c.capsule_radii.has_explicit_radii = p.has_explicit_radii; return c;
}
jobs::ToolFrameSnapshot ToToolSnap(const TeachingPreviewToolFrame& t) { return {t.tcp_id, t.frame_id, {Cz(t.tcp_xyz_mm[0]), Cz(t.tcp_xyz_mm[1]), Cz(t.tcp_xyz_mm[2])}, {Cz(t.tcp_rpy_rad[0]), Cz(t.tcp_rpy_rad[1]), Cz(t.tcp_rpy_rad[2])}}; }
bool IsFrameInSubtree(const planning::TeachingWorldSnapshot& w, std::string_view fid, std::string_view root_fid) noexcept {
    std::string_view cur = fid;
    for (std::size_t h = 0u; h <= w.frames.size(); ++h) { if (cur == root_fid) { return true; } if (cur == "base") { return false; } const planning::TeachingWorldFrame* fr = nullptr; for (const auto& f : w.frames) if (f.frame_id == cur) { fr = &f; break; } if (fr == nullptr) { return false; } cur = fr->parent_id; }
    return false;
}
bool IsRecipeBoundToWpSeam(const planning::TeachingWorldSnapshot& w, std::string_view wp_fid, std::string_view rid) noexcept { for (const auto& sm : w.seams) if (IsFrameInSubtree(w, sm.frame_id, wp_fid)) for (const auto& r : sm.approved_recipe_ids) if (r == rid) return true; return false; }
bool SameWeldBarriers(const BurstProgramIr& a, const BurstProgramIr& b) noexcept {
    if (!b.isr_subroutines.empty() || b.blocks.size() != a.blocks.size()) return false;
    for (std::size_t i = 0u; i < a.blocks.size(); ++i) if (a.blocks[i].kind != b.blocks[i].kind || (a.blocks[i].kind == IrBlockKind::WELD_BARRIER && (a.blocks[i].weld.op != b.blocks[i].weld.op || a.blocks[i].weld.recipe_id != b.blocks[i].weld.recipe_id || a.blocks[i].weld.has_inline_recipe != b.blocks[i].weld.has_inline_recipe)) || (a.blocks[i].kind == IrBlockKind::MOTION_BURST && a.blocks[i].motion_segments.size() != b.blocks[i].motion_segments.size())) return false;
    return true;
}
SourceSpanPod SpanForIr(const BurstProgramIr& ir, const RestrictedIrReport& rep) noexcept {
    if (rep.offending_block_index >= ir.blocks.size()) return {};
    const auto& blk = ir.blocks[rep.offending_block_index]; return (blk.kind == IrBlockKind::MOTION_BURST && rep.offending_segment_index < blk.motion_segments.size()) ? blk.motion_segments[rep.offending_segment_index].span : (blk.kind == IrBlockKind::WELD_BARRIER ? blk.weld.span : blk.span);
}
bool HasPassEvidence(const BurstPreflightResult& pf) noexcept {
    return !pf.samples.empty() && !pf.evidence.has_failed_sample && pf.conflict_out_mask64 == 0ULL && pf.shield_violation_code == 0u &&
           pf.evidence.has_collision_report && pf.evidence.collision.verdict == planning::CollisionVerdict::CLEAR && pf.evidence.has_clearance && pf.evidence.clearance_complete &&
           pf.evidence.clearance_scope == DiagnosticClearanceScope::FULL_TRAJECTORY && std::isfinite(pf.evidence.min_clearance_mm) && pf.evidence.min_clearance_mm >= 0.0 && pf.evidence.min_clearance_mm < kClearanceSentinelMm &&
           pf.evidence.has_zone_report && pf.evidence.zone.verdict == robotcore::safety::ZoneVerdict::CLEAR && pf.evidence.has_shield_run && pf.evidence.shield_verdict == robotcore::safety::Verdict::ACCEPT &&
           pf.evidence.singularity_check_enabled && pf.evidence.has_observed_tcp_speed && std::isfinite(pf.max_tcp_speed_mm_s) && pf.max_tcp_speed_mm_s >= 0.0 && pf.max_tcp_speed_mm_s <= kIsoT1LimitMmS && pf.is_t1_compatible;
}
using BurstCkpts5 = std::array<std::array<double, 11>, 5>;
bool VerifyBoundaryAndCkpts(const robotcore::config::RobotPackage& pkg, uint16_t pmask, const std::array<double, 11>& prev_q,
                            const std::vector<BurstTrajectorySamplePod>& smps, bool rec_nom, std::size_t b_idx,
                            std::vector<BurstCkpts5>& nom_ck, std::array<double, 11>& next_q, const char*& code, const char*& det) {
    if (smps.empty()) return code = "EMPTY_BURST", det = "empty_burst_samples", false;
    const auto& sc = pkg.safety; const int nj = sc.num_joints; const double dt = (sc.cycle_ns > 0ULL) ? (static_cast<double>(sc.cycle_ns) * 1.0e-9) : 0.0;
    if (!std::isfinite(dt) || dt <= 0.0) return code = "INVALID_CONFIG", det = "invalid_cycle_ns", false;
    const auto &qf = smps.front().q_rad, &ql = smps.back().q_rad;
    for (int j = 0; j < 11; ++j) {
        const auto u = static_cast<std::size_t>(j);
        if (!std::isfinite(qf[u]) || !std::isfinite(ql[u])) return code = "BOUNDARY_DISCONTINUITY_FAILED", det = "non_finite_boundary_joint", false;
        if (j >= nj) { if (!(std::fabs(qf[u]) <= 1.0e-9) || !(std::fabs(ql[u]) <= 1.0e-9)) return code = "BOUNDARY_DISCONTINUITY_FAILED", det = "inactive_tail_nonzero", false; continue; }
        if (!std::isfinite(sc.q_min[u]) || !std::isfinite(sc.q_max[u]) || qf[u] < sc.q_min[u] - 1.0e-6 || qf[u] > sc.q_max[u] + 1.0e-6 || ql[u] < sc.q_min[u] - 1.0e-6 || ql[u] > sc.q_max[u] + 1.0e-6)
            return code = "BOUNDARY_DISCONTINUITY_FAILED", det = "boundary_joint_out_of_limits", false;
        const double max_s = (std::isfinite(sc.qd_max[u]) && sc.qd_max[u] > 0.0) ? (sc.qd_max[u] * dt + 1.0e-5) : 0.0;
        if (!(std::fabs(qf[u] - prev_q[u]) <= max_s)) return code = "BOUNDARY_DISCONTINUITY_FAILED", det = "inter_burst_joint_jump", false;
    }
    BurstCkpts5 ck{}; const std::size_t ns = smps.size(), idxs[5] = {0u, (ns - 1u) / 4u, (ns - 1u) / 2u, ((ns - 1u) * 3u) / 4u, ns - 1u};
    for (std::size_t c = 0u; c < 5u; ++c) for (int j = 0; j < nj; ++j) {
        const double qv = smps[idxs[c]].q_rad[static_cast<std::size_t>(j)]; if (!std::isfinite(qv)) return code = "BOUNDARY_DISCONTINUITY_FAILED", det = "non_finite_checkpoint", false;
        ck[c][static_cast<std::size_t>(j)] = qv;
    }
    if (rec_nom) nom_ck.push_back(ck);
    else {
        if (b_idx >= nom_ck.size()) return code = "BRANCH_FLIP_AT_CORNER", det = "corner_burst_count_mismatch", false;
        for (std::size_t c = 0u; c < 5u; ++c) for (int j = 0; j < nj; ++j) if ((pmask & static_cast<uint16_t>(1u << j)) == 0u && !(std::fabs(ck[c][static_cast<std::size_t>(j)] - nom_ck[b_idx][c][static_cast<std::size_t>(j)]) <= kMaxBranchFlipRad)) return code = "BRANCH_FLIP_AT_CORNER", det = "branch_flip_at_corner", false;
    }
    for (int j = 0; j < 11; ++j) next_q[static_cast<std::size_t>(j)] = (j < nj) ? Cz(ck[4][static_cast<std::size_t>(j)]) : 0.0;
    return true;
}
void ShiftFailedEvidence(BurstPreflightResult& pf, std::size_t bi, std::size_t last_bi, uint64_t cur, bool has_c, double min_c, bool has_v, double max_v) noexcept {
    pf.samples.clear(); pf.evidence.total_samples_checked += cur;
    if (pf.evidence.has_failed_sample) pf.evidence.failed_sample_index += cur;
    if (pf.evidence.has_collision_report && pf.evidence.collision.verdict != planning::CollisionVerdict::CLEAR) pf.evidence.collision.segment_index += static_cast<std::size_t>(cur);
    if (pf.evidence.has_zone_report && pf.evidence.zone.verdict != robotcore::safety::ZoneVerdict::CLEAR) pf.evidence.zone.violating_step += static_cast<std::size_t>(cur);
    if (has_v && (pf.failed_stage != BurstPreflightStage::P2_VELOCITY_AND_T1 || pf.evidence.has_observed_tcp_speed) && (!pf.evidence.has_observed_tcp_speed || !std::isfinite(pf.max_tcp_speed_mm_s) || max_v > pf.max_tcp_speed_mm_s)) { pf.max_tcp_speed_mm_s = Cz(max_v); pf.evidence.has_observed_tcp_speed = true; }
    if (bi < last_bi) {
        if (pf.failed_stage != BurstPreflightStage::P4_COLLISION) { pf.evidence.has_collision_report = pf.evidence.has_clearance = pf.evidence.clearance_complete = false; pf.evidence.clearance_scope = DiagnosticClearanceScope::NOT_COMPUTED; }
        if (pf.failed_stage != BurstPreflightStage::P5_WORKSPACE_ZONES) pf.evidence.has_zone_report = false;
    } else if (pf.failed_stage != BurstPreflightStage::P4_COLLISION && has_c && pf.evidence.has_clearance && std::isfinite(pf.evidence.min_clearance_mm)) { pf.evidence.min_clearance_mm = pf.evidence.collision.min_clearance_mm = Cz(std::min(min_c, pf.evidence.min_clearance_mm)); }
}
BurstPreflightResult SynthPf(BurstPreflightStatus st, BurstPreflightStage stg, const char* code, const std::string& det,
                             const TeachingPreviewContext& ctx, SourceSpanPod sp = {}, planning::TeachingWorldStatus wst = planning::TeachingWorldStatus::OK) {
    BurstPreflightResult pf{}; pf.status = st; pf.failed_stage = (stg == BurstPreflightStage::NONE) ? BurstPreflightStage::P1_IK_AND_WEAVE : stg;
    pf.diagnostic_code = code; pf.detail = det; pf.offending_span = sp; pf.world_status = wst;
    pf.evidence.singularity_check_enabled = ctx.package.safety.check_singularity && ctx.package.safety.kinematics_configured; pf.evidence.zones_configured = true; return pf;
}

TeachingPreviewArtifactHandle ExecutePreviewPipeline(const TeachingPreviewRequest& req, const std::atomic<bool>& cancel_f, const std::atomic<bool>& stop_f) noexcept {
    const auto is_canc = [&]() noexcept { return cancel_f.load(std::memory_order_acquire) || stop_f.load(std::memory_order_acquire); };
    const TeachingPreviewContext* rctx = req.context.get();
    auto mk_canc = [&](std::string_view dsha = {}) { return detail::BuildNonPassPreviewArtifact(req.operation_id, rctx, TeachingPreviewOutcome::CANCELLED, "NONE", "PREVIEW_CANCELLED", "cooperative_cancel", "", "", dsha, nullptr, nullptr, nullptr, nullptr, false); };
    auto mk_pre = [&](TeachingPreviewOutcome oc, const char* stg, const char* code, std::string_view d) { return detail::BuildNonPassPreviewArtifact(req.operation_id, rctx, oc, stg, code, d, "", "", "", nullptr, nullptr, nullptr, nullptr, false); };
    try {
        if (is_canc()) return mk_canc();
        if (req.context == nullptr) return mk_pre(TeachingPreviewOutcome::ERROR, "WORLD_VALIDATION", "INVALID_CONTEXT", "null_preview_context");
        const auto& ctx = *req.context; std::string det;
        if (!VerifyTeachingPreviewContextIntegrity(ctx, &det)) return mk_pre(TeachingPreviewOutcome::ERROR, "WORLD_VALIDATION", "PREVIEW_CONTEXT_INVALID", det);
        if (!planning::VerifyTeachingWorldDigestIntegrity(*ctx.world)) return mk_pre(TeachingPreviewOutcome::REJECTED, "WORLD_VALIDATION", "WORLD_GEOMETRY_MISMATCH", "world_deep_digest_failed");
        if (!planning::VerifyTeachingSkillCatalogIntegrity(*ctx.catalog) || !planning::VerifyTeachingApprovedAssetsIntegrity(*ctx.assets) ||
            planning::VerifyWorldAssetBindings(*ctx.world, *ctx.assets, &det) != planning::TeachingCatalogStatus::OK)
            return mk_pre(TeachingPreviewOutcome::ERROR, "WORLD_VALIDATION", "CATALOG_OR_ASSETS_INVALID", det.empty() ? "catalog_or_assets_invalid" : det);
        const planning::TeachingWorldRuntimeCheck nom_wchk{true, ctx.pins.require_fixture, ctx.pins.require_clamp, ctx.now_monotonic_ns, ctx.max_world_age_ns, ctx.world->revision, ctx.world->calibration_revision, ctx.world->world_id, ctx.world->world_sha256, ctx.world->snapshot_sha256, ctx.world->scene_geometry_hash, ctx.pins.required_object_ids};
        if (const auto wst = planning::VerifyTeachingWorldHandle(ctx.world, nom_wchk); wst != planning::TeachingWorldStatus::OK) return mk_pre(TeachingPreviewOutcome::REJECTED, "WORLD_VALIDATION", planning::ToString(wst), "world_runtime_check_failed");
        if (is_canc()) return mk_canc();

        LoweredTeachingProgram owned_prog{}; const LoweredTeachingProgram* pptr = nullptr;
        if (!req.raw_semantic_flow_json.empty()) {
            const auto rst = ResolveAndLowerSemanticSkillFlow(req.raw_semantic_flow_json, *ctx.world, *ctx.catalog, *ctx.assets, {req.program_id, req.module_name, kSemanticLoweringPolicyV10, true}, owned_prog, &det);
            if (rst != SemanticResolveStatus::OK) return mk_pre(TeachingPreviewOutcome::REJECTED, "SEMANTIC_VALIDATION", ToString(rst), det);
            pptr = &owned_prog;
        } else if (req.lowered_program != nullptr) { pptr = req.lowered_program.get(); }
        else { return mk_pre(TeachingPreviewOutcome::ERROR, "SEMANTIC_VALIDATION", "INVALID_REQUEST", "missing_program"); }
        std::string draft_sha;
        if (planning::ComputeTeachingDraftSha256(*pptr, *ctx.world, *ctx.catalog, *ctx.assets, draft_sha, nullptr, &det) != planning::TeachingHashStatus::OK || !planning::IsValidTeachingSha256Hex64(pptr->draft_sha256) || pptr->draft_sha256 != draft_sha)
            return mk_pre(TeachingPreviewOutcome::ERROR, "WORLD_VALIDATION", "DRAFT_INTEGRITY_MISMATCH", det.empty() ? "draft_sha256_missing_or_mismatch" : det);
        const auto& prog = *pptr;
        if (is_canc()) return mk_canc(draft_sha);

        TeachingPreviewEnvelopeStats est{}; planning::TeachingExecutionPins pre_pins{};
        auto fail_post = [&](TeachingPreviewOutcome oc, const char* stg, const char* code, const std::string& d, const BurstPreflightResult& pf) {
            return detail::BuildNonPassPreviewArtifact(req.operation_id, rctx, oc, stg, code, d, prog.semantic_flow.semantic_sha256, prog.native_skill_flow_sha256, draft_sha, &pre_pins, &est, &pf, &prog.source_map, req.allow_repairable);
        };
        RestrictedIrReport nom_ir{};
        if (ValidateTeachingRestrictedIr(prog.burst_ir, ctx, &prog.source_map, nom_ir) != RestrictedIrStatus::OK) {
            const bool is_t1 = (nom_ir.diagnostic_code == "T1_SPEED_LIMIT_EXCEEDED");
            return fail_post(TeachingPreviewOutcome::REJECTED, is_t1 ? "P2_VELOCITY_AND_T1" : "P1_IK_AND_WEAVE", nom_ir.diagnostic_code.c_str(), nom_ir.detail,
                             SynthPf(is_t1 ? BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED : BurstPreflightStatus::INVALID_CONFIG, is_t1 ? BurstPreflightStage::P2_VELOCITY_AND_T1 : BurstPreflightStage::P1_IK_AND_WEAVE, nom_ir.diagnostic_code.c_str(), nom_ir.detail, ctx, SpanForIr(prog.burst_ir, nom_ir)));
        }
        for (const auto& blk : prog.burst_ir.blocks)
            if (blk.kind == IrBlockKind::WELD_BARRIER && !IsRecipeBoundToWpSeam(*ctx.world, ctx.pins.workpiece_frame_id, blk.weld.recipe_id))
                return fail_post(TeachingPreviewOutcome::ERROR, "P1_IK_AND_WEAVE", "UNAPPROVED_WELD_RECIPE", "recipe_unbound_to_workpiece_seam", SynthPf(BurstPreflightStatus::INVALID_CONFIG, BurstPreflightStage::P1_IK_AND_WEAVE, "UNAPPROVED_WELD_RECIPE", "recipe_unbound_to_workpiece_seam", ctx, blk.weld.span));
        const planning::TeachingVerificationPolicyExtras pex{req.verifier_version, req.optional_payload.get(), req.optional_rated_envelope.get()};
        const planning::TeachingCalibrationHashInput* opt_calib = req.has_calibration ? &req.calibration : nullptr;
        if (planning::BuildTeachingExecutionPins(ctx, prog.resolved_recipe_ids, pre_pins, opt_calib, pex, &det) != planning::TeachingHashStatus::OK || pre_pins.recipe_content_hash != prog.recipe_content_hash)
            return fail_post(TeachingPreviewOutcome::REJECTED, "WORLD_VALIDATION", "WORLD_GEOMETRY_MISMATCH", det.empty() ? "pins_build_failed" : det, SynthPf(BurstPreflightStatus::WORLD_REJECTED, BurstPreflightStage::WORLD_VALIDATION, "WORLD_GEOMETRY_MISMATCH", det, ctx, {}, planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH));
        if (req.has_expected_pins && planning::VerifyTeachingExecutionPinsMatch(req.expected_pins, pre_pins, &det) != planning::TeachingHashStatus::OK)
            return fail_post(TeachingPreviewOutcome::REJECTED, "WORLD_VALIDATION", "WORLD_GEOMETRY_MISMATCH", "expected_pin_mismatch:" + det, SynthPf(BurstPreflightStatus::WORLD_REJECTED, BurstPreflightStage::WORLD_VALIDATION, "WORLD_GEOMETRY_MISMATCH", "expected_pin_mismatch:" + det, ctx, {}, planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH));

        const auto tool_snap = ToToolSnap(ctx.tool); const auto col_cfg = ToColCfg(ctx.collision_policy);
        const uint16_t pmask = planning::ComputeJointKindMask11(ctx.package);
        const planning::TeachingWorldValidationPolicy cwpol{true, ctx.pins.require_fixture, ctx.pins.require_clamp, 0.0, ctx.pins.required_object_ids};
        std::size_t last_bi = 0u, nom_bursts = 0u; for (std::size_t bi = 0u; bi < prog.burst_ir.blocks.size(); ++bi) if (prog.burst_ir.blocks[bi].kind == IrBlockKind::MOTION_BURST) last_bi = bi;
        std::vector<BurstCkpts5> nom_ck; nom_ck.reserve(prog.burst_ir.blocks.size());
        std::vector<BurstTrajectorySamplePod> nom_smps; std::vector<TeachingSimulationTimelineMarker> markers = nom_ir.simulation_markers;
        double w_clr = std::numeric_limits<double>::infinity(), w_v = 0.0; bool w_has_c = false, w_has_v = false; TeachingPreviewArtifactHandle early;
        auto eval_pose = [&](const BurstProgramIr& ir, const planning::TeachingWorldHandle& aw, const planning::TeachingWorldRuntimeCheck& awchk, int32_t cidx, bool rec) -> bool {
            std::array<double, 11> cur_q = ctx.start_q11; std::size_t b_idx = 0u, m_cur = 0u; uint64_t sc = 0ULL;
            double p_clr = std::numeric_limits<double>::infinity(), p_v = 0.0; bool p_hc = false, p_hv = false;
            for (std::size_t bi = 0u; bi < ir.blocks.size(); ++bi) {
                if (is_canc()) { early = mk_canc(draft_sha); return false; }
                const auto& blk = ir.blocks[bi];
                if (blk.kind == IrBlockKind::WELD_BARRIER) { if (rec && m_cur < markers.size() && markers[m_cur].block_index == static_cast<uint32_t>(bi)) markers[m_cur++].sample_index = sc; continue; }
                BurstPreflightContext pctx{ctx.package, tool_snap, cur_q, true, ctx.payload_velocity_scale, ctx.payload_accel_jerk_scale, ctx.submit_rules.empty() ? nullptr : &ctx.submit_rules, nullptr, 0ULL, col_cfg, &ctx.zones, nullptr, SceneRequirement::REQUIRED_VERIFIED_WORLD, aw, awchk};
                BurstPreflightResult pf{};
                if (RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) != BurstPreflightStatus::OK) { ShiftFailedEvidence(pf, bi, last_bi, sc, p_hc, p_clr, p_hv, p_v); est.failed_corner_index = cidx; early = fail_post(TeachingPreviewOutcome::REJECTED, ToString(pf.failed_stage), pf.diagnostic_code.c_str(), pf.detail, pf); return false; }
                if (!HasPassEvidence(pf)) { est.failed_corner_index = cidx; early = fail_post(TeachingPreviewOutcome::ERROR, "P6_SAFETY_SHIELD_DRY_RUN", "INVALID_CONFIG", "missing_pass_evidence", SynthPf(BurstPreflightStatus::INVALID_CONFIG, BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN, "INVALID_CONFIG", "missing_pass_evidence", ctx, blk.motion_segments.front().span)); return false; }
                const char *cc = nullptr, *cd = nullptr; std::array<double, 11> next_q{};
                if (!VerifyBoundaryAndCkpts(ctx.package, pmask, cur_q, pf.samples, rec, b_idx, nom_ck, next_q, cc, cd)) { est.failed_corner_index = cidx; early = fail_post(TeachingPreviewOutcome::REJECTED, "P1_IK_AND_WEAVE", cc, cd, SynthPf(BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS, BurstPreflightStage::P1_IK_AND_WEAVE, cc, cd, ctx, blk.motion_segments.front().span)); return false; }
                p_clr = p_hc ? std::min(p_clr, pf.evidence.min_clearance_mm) : pf.evidence.min_clearance_mm; p_hc = true;
                p_v = p_hv ? std::max(p_v, pf.max_tcp_speed_mm_s) : pf.max_tcp_speed_mm_s; p_hv = true;
                if (rec) nom_smps.insert(nom_smps.end(), pf.samples.begin(), pf.samples.end());
                sc += static_cast<uint64_t>(pf.samples.size()); cur_q = next_q; ++b_idx;
            }
            if (b_idx == 0u || !p_hc || !p_hv) { est.failed_corner_index = cidx; early = fail_post(TeachingPreviewOutcome::REJECTED, "P1_IK_AND_WEAVE", "EMPTY_BURST", "no_motion_bursts", SynthPf(BurstPreflightStatus::EMPTY_BURST, BurstPreflightStage::P1_IK_AND_WEAVE, "EMPTY_BURST", "no_motion_bursts", ctx)); return false; }
            w_clr = w_has_c ? std::min(w_clr, p_clr) : p_clr; w_has_c = true; w_v = w_has_v ? std::max(w_v, p_v) : p_v; w_has_v = true;
            if (rec) nom_bursts = b_idx;
            return true;
        };

        if (!eval_pose(prog.burst_ir, ctx.world, nom_wchk, -1, true)) return early;
        est.nominal_checked = true; est.nominal_bursts = nom_bursts;
        for (uint32_t mask = 0u; mask < 64u; ++mask) {
            if (is_canc()) return mk_canc(draft_sha);
            const auto t_cor = ComputeCornerTf(ctx.nominal_T_base_workpiece, ctx.envelope, mask); BurstProgramIr sh_ir{};
            if (!planning::ApplyWorkpiecePoseShiftToIr(prog.burst_ir, ctx.package, tool_snap, ctx.nominal_T_base_workpiece, t_cor, sh_ir)) { est.failed_corner_index = static_cast<int32_t>(mask); return fail_post(TeachingPreviewOutcome::REJECTED, "P1_IK_AND_WEAVE", "CORNER_SHIFT_FAILED", "pose_shift_failed", SynthPf(BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS, BurstPreflightStage::P1_IK_AND_WEAVE, "CORNER_SHIFT_FAILED", "pose_shift_failed", ctx)); }
            RestrictedIrReport cir{};
            if (!SameWeldBarriers(prog.burst_ir, sh_ir) || ValidateTeachingRestrictedIr(sh_ir, ctx, &prog.source_map, cir) != RestrictedIrStatus::OK) {
                est.failed_corner_index = static_cast<int32_t>(mask);
                const char* cc = cir.diagnostic_code.empty() ? "CORNER_IR_INVALID" : cir.diagnostic_code.c_str();
                const std::string cd = cir.detail.empty() ? "shifted_corner_ir_failed_restricted_validation" : cir.detail;
                return fail_post(TeachingPreviewOutcome::REJECTED, "P1_IK_AND_WEAVE", cc, cd, SynthPf(BurstPreflightStatus::INVALID_CONFIG, BurstPreflightStage::P1_IK_AND_WEAVE, cc, cd, ctx, cir.diagnostic_code.empty() ? SourceSpanPod{} : SpanForIr(sh_ir, cir)));
            }
            planning::TeachingWorldHandle cw{}; std::string cwd;
            if (!planning::BuildShiftedTeachingCornerWorld(*ctx.world, ctx.pins.workpiece_frame_id, ctx.nominal_T_base_workpiece, t_cor, cwpol, cw, &cwd)) { est.failed_corner_index = static_cast<int32_t>(mask); return fail_post(TeachingPreviewOutcome::REJECTED, "WORLD_VALIDATION", "CORNER_WORLD_SHIFT_FAILED", cwd, SynthPf(BurstPreflightStatus::WORLD_REJECTED, BurstPreflightStage::WORLD_VALIDATION, "CORNER_WORLD_SHIFT_FAILED", cwd, ctx, {}, planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH)); }
            auto cwchk = nom_wchk; cwchk.expected_world_sha256 = cw->world_sha256; cwchk.expected_snapshot_sha256 = cw->snapshot_sha256; cwchk.expected_scene_geometry_hash = cw->scene_geometry_hash;
            if (!eval_pose(sh_ir, cw, cwchk, static_cast<int32_t>(mask), false)) return early;
            est.corners_checked = static_cast<uint8_t>(mask + 1u);
        }
        if (is_canc()) return mk_canc(draft_sha);
        if (!VerifyTeachingPreviewContextIntegrity(ctx, &det) || !planning::VerifyTeachingWorldDigestIntegrity(*ctx.world)) return fail_post(TeachingPreviewOutcome::REJECTED, "WORLD_VALIDATION", "WORLD_GEOMETRY_MISMATCH", "post_sweep_integrity_failed", SynthPf(BurstPreflightStatus::WORLD_REJECTED, BurstPreflightStage::WORLD_VALIDATION, "WORLD_GEOMETRY_MISMATCH", "post_sweep_integrity_failed", ctx, {}, planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH));
        if (!w_has_c || !std::isfinite(w_clr) || w_clr < 0.0 || w_clr >= kClearanceSentinelMm || !w_has_v || !std::isfinite(w_v) || w_v < 0.0 || w_v > kIsoT1LimitMmS) return fail_post(TeachingPreviewOutcome::ERROR, "P6_SAFETY_SHIELD_DRY_RUN", "INCOMPLETE_VERIFICATION_EVIDENCE", "incomplete_aggregate_envelope_evidence", SynthPf(BurstPreflightStatus::INVALID_CONFIG, BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN, "INCOMPLETE_VERIFICATION_EVIDENCE", "incomplete_aggregate_envelope_evidence", ctx));
        BurstPreflightResult agg{}; agg.status = BurstPreflightStatus::OK; agg.failed_stage = BurstPreflightStage::NONE; agg.diagnostic_code = "OK"; agg.max_tcp_speed_mm_s = Cz(w_v); agg.is_t1_compatible = true; agg.samples = std::move(nom_smps);
        agg.evidence.has_collision_report = agg.evidence.has_clearance = agg.evidence.clearance_complete = agg.evidence.zones_configured = agg.evidence.has_zone_report = agg.evidence.has_shield_run = agg.evidence.singularity_check_enabled = agg.evidence.has_observed_tcp_speed = true;
        agg.evidence.collision = {planning::CollisionVerdict::CLEAR, "", 0u, -1, Cz(w_clr)}; agg.evidence.min_clearance_mm = Cz(w_clr); agg.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
        agg.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR; agg.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT; agg.evidence.total_samples_checked = static_cast<uint64_t>(agg.samples.size());
        planning::TeachingEnvelopeReport env_rep{{planning::TemplateGateStatus::OK, true, true, 64u, -1, BurstPreflightStage::NONE, "OK", ""}, {}, true, true, Cz(w_clr), Cz(w_v), nom_bursts, agg.samples.size(), nom_ir.resolved_recipe_ids};
        return detail::BuildPassPreviewArtifact(req.operation_id, ctx, prog, agg, env_rep, markers, opt_calib, pex, pre_pins, req.has_expected_pins ? &req.expected_pins : nullptr);
    } catch (...) { return mk_pre(TeachingPreviewOutcome::ERROR, "WORLD_VALIDATION", "INTERNAL_ERROR", "worker_pipeline_exception"); }
}
}  // namespace

struct TeachingPreviewWorker::Impl {
    struct QueuedJob { TeachingPreviewRequest request{}; CompletionCallback callback{}; std::shared_ptr<std::atomic<bool>> cancel_flag; bool cancel_requested = false; };
    struct CompletedEntry { std::string operation_id; TeachingPreviewArtifactHandle artifact; };
    mutable std::mutex mu; std::condition_variable cv_work, cv_done; std::atomic<bool> stop_flag{false};
    bool stop_requested = false, running = false, worker_exited = false, has_queued = false, has_active = false, active_cancel_requested = false;
    QueuedJob queued{}; std::string active_op_id; std::shared_ptr<std::atomic<bool>> active_cancel_flag;
    std::array<CompletedEntry, kMaxRetainedPreviewArtifacts> completed{}; std::size_t comp_head = 0u, comp_count = 0u;
    TeachingPreviewWorkerStats stats{}; std::thread worker_thread; std::thread::id worker_tid{};

    const CompletedEntry* FindLocked(std::string_view op_id) const noexcept { for (std::size_t i = 0u; i < comp_count; ++i) { const auto& e = completed[(comp_head + i) % kMaxRetainedPreviewArtifacts]; if (e.operation_id == op_id) return &e; } return nullptr; }
    void PushCompletedLocked(std::string&& op_id, TeachingPreviewArtifactHandle art) noexcept { const std::size_t slot = (comp_head + comp_count) % kMaxRetainedPreviewArtifacts; if (comp_count == kMaxRetainedPreviewArtifacts) comp_head = (comp_head + 1u) % kMaxRetainedPreviewArtifacts; else ++comp_count; completed[slot].operation_id = std::move(op_id); completed[slot].artifact = std::move(art); }
    void WorkerLoop() noexcept {
        for (;;) {
            QueuedJob job{};
            try {
                { std::unique_lock<std::mutex> lk(mu); cv_work.wait(lk, [&]() { return stop_requested || has_queued; }); if (stop_requested && !has_queued) { running = false; worker_exited = true; stats.worker_thread_count = 0u; cv_done.notify_all(); return; } job = std::move(queued); queued = {}; has_queued = false; has_active = true; active_op_id.assign(job.request.operation_id); active_cancel_flag = job.cancel_flag; active_cancel_requested = job.cancel_requested; }
                TeachingPreviewArtifactHandle art = ExecutePreviewPipeline(job.request, *job.cancel_flag, stop_flag), published;
                {
                    std::lock_guard<std::mutex> lk(mu);
                    if ((active_cancel_requested || stop_requested) && (art == nullptr || art->outcome != TeachingPreviewOutcome::CANCELLED)) {
                        const std::string_view dsha = (art != nullptr && planning::IsValidTeachingSha256Hex64(art->draft_sha256)) ? std::string_view(art->draft_sha256) : std::string_view{};
                        art = detail::BuildNonPassPreviewArtifact(job.request.operation_id, job.request.context.get(), TeachingPreviewOutcome::CANCELLED, "NONE", "PREVIEW_CANCELLED", "cancelled_before_publish", "", "", dsha, nullptr, nullptr, nullptr, nullptr, false);
                    }
                    if (art != nullptr) { ++((art->outcome == TeachingPreviewOutcome::PASS) ? stats.completed_pass_count : (art->outcome == TeachingPreviewOutcome::REJECTED) ? stats.completed_reject_count : (art->outcome == TeachingPreviewOutcome::ERROR) ? stats.completed_error_count : stats.completed_cancel_count); }
                    published = art; PushCompletedLocked(std::move(job.request.operation_id), published);
                    has_active = false; active_op_id.clear(); active_cancel_flag.reset(); active_cancel_requested = false; cv_done.notify_all();
                }
                if (job.callback) { try { job.callback(published); } catch (...) {} }
            } catch (...) { std::lock_guard<std::mutex> lk(mu); has_active = false; active_op_id.clear(); active_cancel_flag.reset(); active_cancel_requested = false; cv_done.notify_all(); }
        }
    }
};

TeachingPreviewWorker::TeachingPreviewWorker() : impl_(std::make_unique<Impl>()) {
    std::lock_guard<std::mutex> lk(impl_->mu); impl_->active_op_id.reserve(128u); impl_->running = true; impl_->stats.worker_thread_count = 1u;
    impl_->worker_thread = std::thread([p = impl_.get()]() { p->WorkerLoop(); }); impl_->worker_tid = impl_->worker_thread.get_id();
}
TeachingPreviewWorker::~TeachingPreviewWorker() noexcept { Stop(); }
void TeachingPreviewWorker::Stop() noexcept {
    if (!impl_) return;
    std::thread to_join; bool wait_exited = false;
    {
        std::lock_guard<std::mutex> lk(impl_->mu); impl_->stop_requested = true; impl_->stop_flag.store(true, std::memory_order_release);
        if (impl_->has_queued) { impl_->queued.cancel_requested = true; if (impl_->queued.cancel_flag) impl_->queued.cancel_flag->store(true, std::memory_order_release); }
        if (impl_->has_active) { impl_->active_cancel_requested = true; if (impl_->active_cancel_flag) impl_->active_cancel_flag->store(true, std::memory_order_release); }
        impl_->cv_work.notify_all(); impl_->cv_done.notify_all();
        const bool is_self = (std::this_thread::get_id() == impl_->worker_tid);
        if (!is_self && impl_->worker_thread.joinable()) to_join = std::move(impl_->worker_thread);
        else if (!is_self && !impl_->worker_exited) wait_exited = true;
    }
    if (to_join.joinable()) { try { to_join.join(); } catch (...) {} }
    else if (wait_exited) { std::unique_lock<std::mutex> lk(impl_->mu); impl_->cv_done.wait(lk, [&]() { return impl_->worker_exited; }); }
}
TeachingWorkerStatus TeachingPreviewWorker::SubmitPreview(const TeachingPreviewRequest& req, CompletionCallback cb, std::string* det) noexcept {
    try {
        if (det != nullptr) det->clear();
        if (!impl_) return SetStr(det, "worker_uninitialized"), TeachingWorkerStatus::WORKER_STOPPED;
        if (!detail::IsSafeTeachingPreviewOpId(req.operation_id)) return SetStr(det, "invalid_operation_id"), TeachingWorkerStatus::INVALID_REQUEST;
        if (req.context == nullptr) return SetStr(det, "null_preview_context"), TeachingWorkerStatus::INVALID_REQUEST;
        const bool has_raw = !req.raw_semantic_flow_json.empty(), has_low = (req.lowered_program != nullptr);
        if (has_raw == has_low) return SetStr(det, has_raw ? "ambiguous_dual_program_input" : "missing_program"), TeachingWorkerStatus::INVALID_REQUEST;
        if (has_raw && req.raw_semantic_flow_json.size() > kMaxSemanticFlowJsonBytes) return SetStr(det, "semantic_flow_exceeds_max_bytes"), TeachingWorkerStatus::INVALID_REQUEST;
        if (!detail::IsSafeTeachingPreviewOpId(req.program_id) || !detail::IsSafeTeachingPreviewOpId(req.module_name)) return SetStr(det, "invalid_program_or_module_id"), TeachingWorkerStatus::INVALID_REQUEST;
        std::lock_guard<std::mutex> lk(impl_->mu);
        if (impl_->stop_requested || !impl_->running) return SetStr(det, "worker_stopped"), TeachingWorkerStatus::WORKER_STOPPED;
        if (impl_->has_active || impl_->has_queued) { ++impl_->stats.rejected_busy_count; return SetStr(det, "preview_worker_busy"), TeachingWorkerStatus::PREVIEW_BUSY; }
        if (impl_->FindLocked(req.operation_id) != nullptr) return SetStr(det, "duplicate_operation_id"), TeachingWorkerStatus::INVALID_REQUEST;
        impl_->queued = {req, std::move(cb), std::make_shared<std::atomic<bool>>(false), false}; impl_->has_queued = true; ++impl_->stats.submitted_count;
        impl_->cv_work.notify_one(); return TeachingWorkerStatus::ACCEPTED;
    } catch (...) { return SetStr(det, "internal_submit_exception"), TeachingWorkerStatus::INVALID_REQUEST; }
}
TeachingWorkerStatus TeachingPreviewWorker::CancelPreview(std::string_view op_id, std::string* det) noexcept {
    try {
        if (det != nullptr) det->clear();
        if (!impl_ || !detail::IsSafeTeachingPreviewOpId(op_id)) return SetStr(det, "invalid_operation_id"), TeachingWorkerStatus::INVALID_REQUEST;
        std::lock_guard<std::mutex> lk(impl_->mu);
        if (impl_->has_queued && impl_->queued.request.operation_id == op_id) { impl_->queued.cancel_requested = true; impl_->queued.cancel_flag->store(true, std::memory_order_release); impl_->cv_work.notify_one(); return TeachingWorkerStatus::CANCELLING; }
        if (impl_->has_active && impl_->active_op_id == op_id) { impl_->active_cancel_requested = true; impl_->active_cancel_flag->store(true, std::memory_order_release); return TeachingWorkerStatus::CANCELLING; }
        return (impl_->FindLocked(op_id) != nullptr) ? (SetStr(det, "operation_already_terminal"), TeachingWorkerStatus::ALREADY_TERMINAL) : (SetStr(det, "operation_not_found"), TeachingWorkerStatus::NOT_FOUND);
    } catch (...) { return SetStr(det, "internal_cancel_exception"), TeachingWorkerStatus::INVALID_REQUEST; }
}
TeachingWorkerJobState TeachingPreviewWorker::GetJobState(std::string_view op_id) const noexcept {
    if (!impl_ || !detail::IsSafeTeachingPreviewOpId(op_id)) return TeachingWorkerJobState::NOT_FOUND;
    std::lock_guard<std::mutex> lk(impl_->mu);
        if (impl_->has_queued && impl_->queued.request.operation_id == op_id) return impl_->queued.cancel_requested ? TeachingWorkerJobState::CANCELLING : TeachingWorkerJobState::QUEUED;
    if (impl_->has_active && impl_->active_op_id == op_id) return impl_->active_cancel_requested ? TeachingWorkerJobState::CANCELLING : TeachingWorkerJobState::RUNNING;
    if (const auto* e = impl_->FindLocked(op_id); e != nullptr && e->artifact != nullptr) return static_cast<TeachingWorkerJobState>(static_cast<uint8_t>(TeachingWorkerJobState::COMPLETED_PASS) + static_cast<uint8_t>(e->artifact->outcome));
    return TeachingWorkerJobState::NOT_FOUND;
}
TeachingPreviewArtifactHandle TeachingPreviewWorker::GetPreviewArtifact(std::string_view op_id) const noexcept { if (!impl_ || !detail::IsSafeTeachingPreviewOpId(op_id)) return nullptr; std::lock_guard<std::mutex> lk(impl_->mu); const auto* e = impl_->FindLocked(op_id); return (e != nullptr) ? e->artifact : nullptr; }
TeachingWorkerStatus TeachingPreviewWorker::WaitForCompletion(std::string_view op_id, uint32_t timeout_ms, TeachingPreviewArtifactHandle& out_art) noexcept {
    try {
        out_art.reset(); if (!impl_ || !detail::IsSafeTeachingPreviewOpId(op_id)) return TeachingWorkerStatus::INVALID_REQUEST;
        std::unique_lock<std::mutex> lk(impl_->mu);
        if (const auto* e = impl_->FindLocked(op_id); e != nullptr) { out_art = e->artifact; return TeachingWorkerStatus::OK; }
        const auto is_pend = [&]() noexcept { return (impl_->has_queued && impl_->queued.request.operation_id == op_id) || (impl_->has_active && impl_->active_op_id == op_id); };
        if (!is_pend()) return TeachingWorkerStatus::NOT_FOUND;
        if (std::this_thread::get_id() == impl_->worker_tid) return TeachingWorkerStatus::TIMEOUT;
        impl_->cv_done.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&]() { return impl_->FindLocked(op_id) != nullptr || !is_pend(); });
        if (const auto* e = impl_->FindLocked(op_id); e != nullptr) { out_art = e->artifact; return TeachingWorkerStatus::OK; }
        return is_pend() ? TeachingWorkerStatus::TIMEOUT : TeachingWorkerStatus::NOT_FOUND;
    } catch (...) { out_art.reset(); return TeachingWorkerStatus::INVALID_REQUEST; }
}
bool TeachingPreviewWorker::IsBusy() const noexcept { if (!impl_) return false; std::lock_guard<std::mutex> lk(impl_->mu); return impl_->has_active || impl_->has_queued; }
bool TeachingPreviewWorker::IsRunning() const noexcept { if (!impl_) return false; std::lock_guard<std::mutex> lk(impl_->mu); return impl_->running; }
TeachingPreviewWorkerStats TeachingPreviewWorker::GetStats() const noexcept { if (!impl_) return {}; std::lock_guard<std::mutex> lk(impl_->mu); return impl_->stats; }
}  // namespace robotcontroller::exec
