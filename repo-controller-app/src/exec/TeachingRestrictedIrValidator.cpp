// Non-RT Phase-1 Teaching Restricted IR Validator & Autonomy Budget Gate (AI-TEACH-01-CF06, R3).
// Rejects every IR construct outside approved Cartesian LIN motion bursts and paired simulation-only WELD_BARRIERs.
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace robotcontroller::exec {
namespace {
constexpr double kMaxCartCoordMm = 10000.0, kMaxCartRpyRad = 6.28318530717958647692 + 1.0e-6;
constexpr double kIsoT1MaxLinearSpeedMmS = 250.0, kMinLinearSpeedMmS = 0.5;

bool ParseSpanNodeId(const SourceSpanPod& sp, std::string_view& out_id) noexcept {
    std::size_t len = 0u;
    while (len < sizeof(sp.node_id) && sp.node_id[len] != '\0') ++len;
    if (len == sizeof(sp.node_id)) { out_id = {}; return false; }
    out_id = std::string_view(sp.node_id, len); return true;
}
bool IsSafeAsciiId(std::string_view s, std::size_t max_len = kMaxNativeNodeIdBytes) noexcept {
    if (s.empty() || s.size() > max_len) return false;
    for (unsigned char c : s)
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    if (s.size() == 3u || s.size() == 4u) {
        char up[4]{};
        for (std::size_t i = 0u; i < s.size(); ++i) up[i] = (s[i] >= 'a' && s[i] <= 'z') ? static_cast<char>(s[i] - 'a' + 'A') : s[i];
        const std::string_view u(up, s.size());
        if (u == "CON" || u == "PRN" || u == "AUX" || u == "NUL") return false;
        if (s.size() == 4u && up[3] >= '1' && up[3] <= '9' && (u.substr(0u, 3u) == "COM" || u.substr(0u, 3u) == "LPT")) return false;
    }
    return true;
}
bool IsRecipeBoundToWorldSeam(const planning::TeachingWorldSnapshot& world, std::string_view recipe_id) noexcept {
    for (const auto& seam : world.seams)
        for (const auto& rid : seam.approved_recipe_ids) if (rid == recipe_id) return true;
    return false;
}
template <std::size_t N> bool AllZeroFinite(const std::array<double, N>& a) noexcept {
    for (double v : a) if (!std::isfinite(v) || v != 0.0) return false;
    return true;
}
bool IsValidCartTarget(const std::array<double, 6>& p) noexcept {
    for (std::size_t i = 0u; i < 3u; ++i) if (!std::isfinite(p[i]) || std::fabs(p[i]) > kMaxCartCoordMm) return false;
    for (std::size_t i = 3u; i < 6u; ++i) if (!std::isfinite(p[i]) || std::fabs(p[i]) > kMaxCartRpyRad) return false;
    return true;
}
RestrictedIrStatus FailIr(RestrictedIrReport& rep, RestrictedIrStatus st, const char* code, const char* det, uint32_t bi = 0u, uint32_t si = 0u) noexcept {
    rep.status = st; rep.offending_block_index = bi; rep.offending_segment_index = si;
    rep.resolved_recipe_ids.clear(); rep.simulation_markers.clear();
    try { rep.diagnostic_code = code; rep.detail = det; } catch (...) { rep.diagnostic_code.clear(); rep.detail.clear(); }
    return st;
}
}  // namespace

RestrictedIrStatus ValidateTeachingRestrictedIr(
    const BurstProgramIr& ir, const TeachingPreviewContext& ctx, const std::vector<SemanticSourceMapEntry>* optional_source_map,
    RestrictedIrReport& out_report) noexcept {
    try {
        out_report = {};
        std::string ctx_det;
        if (!VerifyTeachingPreviewContextIntegrity(ctx, &ctx_det))
            return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "PREVIEW_CONTEXT_INVALID", "preview_context_integrity_failed");
        if (ir.schema_version != "burst-ir/1.0")
            return FailIr(out_report, RestrictedIrStatus::INVALID_HEADER_OR_EMPTY, "UNSUPPORTED_IR_SCHEMA", "expected_burst_ir_1_0");
        if (!ir.isr_subroutines.empty())
            return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_ISR_SUBROUTINE, "FORBIDDEN_ISR_SUBROUTINE", "interrupt_subroutines_forbidden_in_teaching_phase1");
        if (ir.blocks.empty())
            return FailIr(out_report, RestrictedIrStatus::INVALID_HEADER_OR_EMPTY, "EMPTY_BURST", "ir_has_no_blocks");
        if (ir.blocks.size() > kMaxRestrictedIrBlocks)
            return FailIr(out_report, RestrictedIrStatus::BUDGET_EXCEEDED, "IR_BLOCK_BUDGET_EXCEEDED", "exceeds_64_ir_blocks");

        bool inside_arc = false, has_motion_in_arc = false, has_motion_outside_arc = false;
        std::string active_recipe;
        std::size_t mapped_idx = 0u;
        std::vector<std::string_view> seen_native_ids; seen_native_ids.reserve(ir.blocks.size() * 2u);
        auto verify_source_map = [&](std::string_view nid, uint32_t bi, uint32_t si, bool is_wb, std::string& out_sem_id) -> bool {
            out_sem_id.clear();
            if (optional_source_map == nullptr) return nid.empty() || IsSafeAsciiId(nid);
            if (!IsSafeAsciiId(nid) || mapped_idx >= optional_source_map->size()) return false;
            for (const auto& prev : seen_native_ids) if (prev == nid) return false;
            const auto& e = (*optional_source_map)[mapped_idx];
            if (e.native_node_id != nid || e.block_index != bi || e.segment_index != si || e.is_weld_barrier != is_wb || !IsSafeAsciiId(e.semantic_node_id, 128u)) return false;
            seen_native_ids.push_back(nid); out_sem_id = e.semantic_node_id; ++mapped_idx; return true;
        };

        auto sc_tool = ctx.package.safety;
        for (std::size_t i = 0u; i < 3u; ++i) { sc_tool.tcp_xyz_mm[i] = ctx.tool.tcp_xyz_mm[i]; sc_tool.tcp_rpy_rad[i] = ctx.tool.tcp_rpy_rad[i]; }
        const double max_speed_mm_s = (sc_tool.check_process && std::isfinite(sc_tool.travel_speed_max_mm_s) && sc_tool.travel_speed_max_mm_s > 0.0)
                                          ? std::min(kIsoT1MaxLinearSpeedMmS, sc_tool.travel_speed_max_mm_s) : kIsoT1MaxLinearSpeedMmS;

        for (std::size_t bi = 0u; bi < ir.blocks.size(); ++bi) {
            const auto& blk = ir.blocks[bi]; const auto bi32 = static_cast<uint32_t>(bi);
            if (blk.kind == IrBlockKind::MOTION_BURST) {
                if (blk.motion_segments.empty())
                    return FailIr(out_report, RestrictedIrStatus::INVALID_HEADER_OR_EMPTY, "EMPTY_BURST", "empty_motion_burst_block", bi32, 0u);
                if (blk.weld.has_inline_recipe || !blk.weld.recipe_id.empty())
                    return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, "FORBIDDEN_MOTION_ATTRIBUTE", "unexpected_weld_payload_on_motion_burst", bi32, 0u);
                const uint8_t exp_flags = inside_arc ? kSpanFlagInsideSeam : 0u;
                std::string_view bnid, first_snid;
                if (!ParseSpanNodeId(blk.span, bnid) || !ParseSpanNodeId(blk.motion_segments[0].span, first_snid))
                    return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "UNTERMINATED_SPAN_NODE_ID", "unterminated_motion_span_node_id", bi32, 0u);
                if (blk.span.dialect != SourceDialect::SKILL_FLOW_JSON || blk.span.flags != exp_flags ||
                    (optional_source_map != nullptr && (bnid.empty() || bnid != first_snid)) ||
                    (optional_source_map == nullptr && !bnid.empty() && !IsSafeAsciiId(bnid)))
                    return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "SOURCE_MAP_MISMATCH", "motion_burst_block_span_mismatch", bi32, 0u);
                ++out_report.motion_burst_count;
                for (std::size_t si = 0u; si < blk.motion_segments.size(); ++si) {
                    const auto& seg = blk.motion_segments[si]; const auto si32 = static_cast<uint32_t>(si);
                    if (seg.kind != MotionPrimitiveKind::LIN)
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_MOTION_PRIMITIVE, "FORBIDDEN_MOTION_PRIMITIVE", "only_cartesian_lin_permitted_in_phase1", bi32, si32);
                    if (seg.space != TargetSpaceKind::CARTESIAN_MM_RPY_RAD)
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, "FORBIDDEN_TARGET_SPACE", "joint_space_target_forbidden_in_phase1", bi32, si32);
                    if (!std::isfinite(seg.c_dis_mm) || seg.c_dis_mm != 0.0 || seg.has_weave ||
                        seg.weave.pattern != welding::WeavePattern::NONE || !std::isfinite(seg.weave.amplitude_mm) || seg.weave.amplitude_mm != 0.0 ||
                        seg.use_rtcp || seg.has_ext_axes || seg.ex_ax_ignore_mask != 0u || !seg.triggers.empty() || !seg.recipe_id.empty())
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, "FORBIDDEN_MOTION_ATTRIBUTE", "weave_rtcp_ext_cdis_triggers_or_recipe_forbidden", bi32, si32);
                    if (!IsValidCartTarget(seg.target_xyz_rpy_mm_rad) || !AllZeroFinite(seg.target_q_rad) || !AllZeroFinite(seg.aux_xyz_rpy_mm_rad))
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, "INVALID_MOTION_TARGET", "non_finite_out_of_bounds_or_nonzero_joint_aux_target", bi32, si32);
                    if (!std::isfinite(seg.speed_mm_s) || seg.speed_mm_s < kMinLinearSpeedMmS || seg.speed_mm_s > max_speed_mm_s ||
                        !std::isfinite(seg.vel_scale) || seg.vel_scale <= 0.0 || seg.vel_scale > 1.0)
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, "T1_SPEED_LIMIT_EXCEEDED", "segment_speed_outside_t1_bounds", bi32, si32);
                    if ((seg.span.flags & kSpanFlagRelativeMotion) != 0u)
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, "FORBIDDEN_RELATIVE_MOTION", "relative_motion_flag_forbidden_in_phase1", bi32, si32);
                    if (seg.span.flags != exp_flags)
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_MOTION_ATTRIBUTE, "FORBIDDEN_SPAN_FLAGS", "motion_segment_span_flags_mismatch", bi32, si32);
                    if (seg.span.dialect != SourceDialect::SKILL_FLOW_JSON)
                        return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "SOURCE_MAP_MISMATCH", "motion_segment_span_dialect_mismatch", bi32, si32);
                    std::string_view snid;
                    if (!ParseSpanNodeId(seg.span, snid))
                        return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "UNTERMINATED_SPAN_NODE_ID", "unterminated_segment_span_node_id", bi32, si32);
                    std::string sem_id;
                    if (!verify_source_map(snid, bi32, si32, false, sem_id))
                        return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "SOURCE_MAP_MISMATCH", "motion_segment_source_map_mismatch", bi32, si32);
                    if (inside_arc) has_motion_in_arc = true; else has_motion_outside_arc = true;
                    if (++out_report.lin_segment_count > kMaxRestrictedLinSegments)
                        return FailIr(out_report, RestrictedIrStatus::BUDGET_EXCEEDED, "IR_SEGMENT_BUDGET_EXCEEDED", "exceeds_512_lin_segments", bi32, si32);
                }
            } else if (blk.kind == IrBlockKind::WELD_BARRIER) {
                if (!blk.motion_segments.empty() || (blk.weld.op != WeldBarrierOpKind::ARC_START && blk.weld.op != WeldBarrierOpKind::ARC_END) ||
                    blk.weld.has_inline_recipe || blk.weld.recipe_id.empty())
                    return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, "FORBIDDEN_WELD_BARRIER", "invalid_weld_barrier_op_or_inline_recipe", bi32, 0u);
                const auto* rec_entry = planning::FindApprovedRecipe(*ctx.assets, blk.weld.recipe_id);
                if (rec_entry == nullptr || !IsRecipeBoundToWorldSeam(*ctx.world, blk.weld.recipe_id) ||
                    welding::ValidateWeldRecipe(rec_entry->recipe, sc_tool) != welding::WeldStatus::OK)
                    return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "UNAPPROVED_WELD_RECIPE", "weld_barrier_recipe_not_approved_or_unbound", bi32, 0u);
                std::string_view wnid, bnid;
                if (!ParseSpanNodeId(blk.weld.span, wnid) || !ParseSpanNodeId(blk.span, bnid))
                    return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "UNTERMINATED_SPAN_NODE_ID", "unterminated_weld_barrier_span_node_id", bi32, 0u);
                if (blk.span.dialect != SourceDialect::SKILL_FLOW_JSON || blk.span.flags != kSpanFlagInsideSeam ||
                    blk.weld.span.dialect != SourceDialect::SKILL_FLOW_JSON || blk.weld.span.flags != kSpanFlagInsideSeam ||
                    (optional_source_map != nullptr && (wnid.empty() || wnid != bnid)) ||
                    (optional_source_map == nullptr && !bnid.empty() && !IsSafeAsciiId(bnid)))
                    return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "SOURCE_MAP_MISMATCH", "weld_barrier_span_mismatch", bi32, 0u);
                std::string sem_id;
                if (!verify_source_map(wnid, bi32, 0u, true, sem_id))
                    return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "SOURCE_MAP_MISMATCH", "weld_barrier_source_map_mismatch", bi32, 0u);
                if (blk.weld.op == WeldBarrierOpKind::ARC_START) {
                    if (inside_arc || !has_motion_outside_arc)
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, "INVALID_ARC_SEQUENCE", "nested_or_unapproached_arc_start", bi32, 0u);
                    inside_arc = true; has_motion_in_arc = false; has_motion_outside_arc = false; active_recipe = blk.weld.recipe_id;
                    if (std::find(out_report.resolved_recipe_ids.begin(), out_report.resolved_recipe_ids.end(), active_recipe) == out_report.resolved_recipe_ids.end())
                        out_report.resolved_recipe_ids.push_back(active_recipe);
                    out_report.simulation_markers.push_back({bi32, 0ULL, SimulationMarkerKind::ARC_START_MARKER, active_recipe, std::string(wnid), std::move(sem_id)});
                } else {
                    if (!inside_arc || !has_motion_in_arc || blk.weld.recipe_id != active_recipe)
                        return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, "INVALID_ARC_SEQUENCE", "mismatched_or_empty_arc_end", bi32, 0u);
                    out_report.simulation_markers.push_back({bi32, 0ULL, SimulationMarkerKind::ARC_END_MARKER, active_recipe, std::string(wnid), std::move(sem_id)});
                    inside_arc = false; has_motion_in_arc = false; has_motion_outside_arc = false; active_recipe.clear();
                    if (++out_report.arc_pair_count > kMaxRestrictedArcPairs)
                        return FailIr(out_report, RestrictedIrStatus::BUDGET_EXCEEDED, "IR_ARC_BUDGET_EXCEEDED", "exceeds_8_seam_arc_pairs", bi32, 0u);
                }
                ++out_report.weld_barrier_count;
            } else {
                return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_BLOCK_KIND, "FORBIDDEN_IR_BLOCK_KIND", "only_motion_burst_and_weld_barrier_permitted", bi32, 0u);
            }
        }

        if (inside_arc || !has_motion_outside_arc || out_report.lin_segment_count < 3u || out_report.arc_pair_count == 0u)
            return FailIr(out_report, RestrictedIrStatus::FORBIDDEN_WELD_BARRIER, "INCOMPLETE_TEACHING_SEQUENCE", "unclosed_arc_missing_retract_or_insufficient_segments");
        if (optional_source_map != nullptr && mapped_idx != optional_source_map->size())
            return FailIr(out_report, RestrictedIrStatus::SOURCE_MAP_OR_RECIPE_MISMATCH, "SOURCE_MAP_MISMATCH", "unused_source_map_entries");
        std::sort(out_report.resolved_recipe_ids.begin(), out_report.resolved_recipe_ids.end());
        out_report.status = RestrictedIrStatus::OK; out_report.diagnostic_code = "OK";
        return RestrictedIrStatus::OK;
    } catch (...) {
        return FailIr(out_report, RestrictedIrStatus::INVALID_HEADER_OR_EMPTY, "INTERNAL_EXCEPTION", "internal_restricted_ir_validator_exception");
    }
}
}  // namespace robotcontroller::exec
