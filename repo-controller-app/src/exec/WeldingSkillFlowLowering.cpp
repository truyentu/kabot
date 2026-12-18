// Deterministic welding semantic-to-native skill-flow/1.0 lowering, source map & IR allowlist (AI-TEACH-01-CF04, R2).
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotcontroller::exec {
namespace detail {
bool IsSafeExecId(std::string_view s) noexcept;
bool IsValidSemanticNodeId(std::string_view s) noexcept;
void ClearParsedFlow(ParsedSemanticSkillFlow& out) noexcept;
}  // namespace detail

namespace {

inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
inline SemanticResolveStatus SetFail(SemanticResolveStatus st, const char* msg, std::string* out_detail) {
    if (out_detail != nullptr) { *out_detail = msg; }
    return st;
}
void ClearLoweredProgram(LoweredTeachingProgram& out) noexcept {
    detail::ClearParsedFlow(out.semantic_flow);
    out.native_skill_flow_json.clear(); out.native_skill_flow_sha256.clear();
    out.recipe_content_hash.clear(); out.draft_sha256.clear(); out.policy_version.clear();
    out.resolved_recipe_ids.clear(); out.source_map.clear();
    out.burst_ir.schema_version.clear(); out.burst_ir.program_id.clear();
    out.burst_ir.module_table.clear(); out.burst_ir.blocks.clear(); out.burst_ir.isr_subroutines.clear();
}
std::string_view SpanNodeIdView(const SourceSpanPod& span) noexcept {
    std::size_t len = 0u;
    while (len < sizeof(span.node_id) && span.node_id[len] != '\0') { ++len; }
    return (len == 0u || len >= sizeof(span.node_id)) ? std::string_view{} : std::string_view(span.node_id, len);
}
std::array<double, 16> MakeSe3(const std::array<double, 6>& p) noexcept {
    const double cr = std::cos(p[3]), sr = std::sin(p[3]), cp = std::cos(p[4]), sp = std::sin(p[4]), cy = std::cos(p[5]), sy = std::sin(p[5]);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, p[0], sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, p[1], -sp, cp * sr, cp * cr, p[2], 0.0, 0.0, 0.0, 1.0};
}
std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0u; r < 4u; ++r) for (std::size_t k = 0u; k < 4u; ++k) for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    c[12] = c[13] = c[14] = 0.0; c[15] = 1.0; return c;
}
bool ExtractXyzRpy(const std::array<double, 16>& m, std::array<double, 6>& out) noexcept {
    for (double v : m) if (!std::isfinite(v)) return false;
    out[0] = CleanZero(m[3]); out[1] = CleanZero(m[7]); out[2] = CleanZero(m[11]);
    const double cp = std::hypot(m[0], m[4]), cp_r = std::hypot(m[9], m[10]);
    out[4] = CleanZero(std::atan2(-m[8], cp));
    if (cp > 1.0e-6 && cp_r > 1.0e-6) { out[3] = CleanZero(std::atan2(m[9], m[10])); out[5] = CleanZero(std::atan2(m[4], m[0])); }
    else { out[3] = 0.0; out[5] = CleanZero(std::atan2(-m[1], m[5])); }
    for (double v : out) if (!std::isfinite(v)) return false;
    return true;
}
bool ComputeFrameToBaseTransform(const planning::TeachingWorldSnapshot& world, std::string_view frame_id, std::array<double, 16>& out_T) noexcept {
    out_T = {1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    std::string_view cur = frame_id;
    std::size_t hops = 0u;
    while (cur != "base") {
        if (++hops > world.frames.size()) return false;
        const planning::TeachingWorldFrame* found = nullptr;
        for (const auto& fr : world.frames) if (fr.frame_id == cur) { found = &fr; break; }
        std::array<double, 16> inv{}; double err = 1.0;
        if (found == nullptr || !adapters::VerifyRigidTransformAndInverse(found->transform_parent_to_frame, inv, err)) return false;
        out_T = MulSe3(found->transform_parent_to_frame, out_T);
        cur = found->parent_id;
    }
    std::array<double, 16> inv_total{}; double err_total = 1.0;
    return adapters::VerifyRigidTransformAndInverse(out_T, inv_total, err_total);
}
bool TransformPoseToBase(const std::array<double, 16>& T, const std::array<double, 6>& local, std::array<double, 6>& out_base) noexcept {
    for (double v : local) if (!std::isfinite(v)) return false;
    return ExtractXyzRpy(MulSe3(T, MakeSe3(local)), out_base);
}
nlohmann::json MakeNativeLinNode(const std::string& nid, const std::array<double, 6>& t, double speed_mm_s) {
    return nlohmann::json{{"c_dis_mm", 0.0}, {"node_id", nid}, {"speed_mm_s", CleanZero(speed_mm_s)},
                          {"target_xyz_rpy_mm_rad", nlohmann::json::array({t[0], t[1], t[2], t[3], t[4], t[5]})}, {"type", "lin"}};
}
nlohmann::json MakeNativeArcNode(const std::string& nid, const char* type_str, const std::string& recipe_id) {
    return nlohmann::json{{"node_id", nid}, {"recipe_id", recipe_id}, {"type", type_str}};
}
bool RegisterNativeId(std::vector<std::pair<std::string, std::string>>& emitted, const std::string& nid, const std::string& sid) {
    if (nid.empty() || nid.size() > kMaxNativeNodeIdBytes || !detail::IsSafeExecId(nid)) return false;
    for (const auto& kv : emitted) if (kv.first == nid) return false;
    emitted.emplace_back(nid, sid); return true;
}
bool IsValidPolicyVersion(std::string_view s) noexcept {
    if (s.empty() || s.size() > 64u) return false;
    for (unsigned char c : s) {
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '/' || c == '.')) return false;
    }
    return true;
}
bool SameParsedFlow(const ParsedSemanticSkillFlow& a, const ParsedSemanticSkillFlow& b) noexcept {
    if (a.schema_version != b.schema_version || a.world_id != b.world_id || a.world_revision != b.world_revision ||
        a.catalog_id != b.catalog_id || a.catalog_revision != b.catalog_revision ||
        a.canonical_semantic_json != b.canonical_semantic_json || a.semantic_sha256 != b.semantic_sha256 ||
        a.nodes.size() != b.nodes.size() || a.groups.size() != b.groups.size()) return false;
    for (std::size_t i = 0u; i < a.nodes.size(); ++i) {
        const auto &x = a.nodes[i], &y = b.nodes[i];
        if (x.node_id != y.node_id || x.skill_id != y.skill_id || x.version != y.version || x.workpiece_ref != y.workpiece_ref ||
            x.seam_ref != y.seam_ref || x.recipe_ref != y.recipe_ref || x.pose_ref != y.pose_ref) return false;
    }
    for (std::size_t i = 0u; i < a.groups.size(); ++i) {
        const auto &x = a.groups[i], &y = b.groups[i];
        if (x.select_node_id != y.select_node_id || x.entry_node_id != y.entry_node_id || x.follow_node_id != y.follow_node_id ||
            x.exit_node_id != y.exit_node_id || x.workpiece_id != y.workpiece_id || x.seam_id != y.seam_id || x.frame_id != y.frame_id ||
            x.recipe_id != y.recipe_id || x.entry_pose_ref != y.entry_pose_ref || x.exit_pose_ref != y.exit_pose_ref || x.path_ref != y.path_ref) return false;
    }
    return true;
}
std::string ComputeDraftSha256(const LoweredTeachingProgram& prog, const planning::TeachingWorldSnapshot& world,
                               const planning::TeachingSkillCatalog& catalog, const SemanticLoweringOptions& opts) {
    nlohmann::json sm = nlohmann::json::array();
    for (const auto& e : prog.source_map) {
        sm.push_back(nlohmann::json{{"block_index", e.block_index}, {"is_weld_barrier", e.is_weld_barrier},
                                    {"native_node_id", e.native_node_id}, {"segment_index", e.segment_index}, {"semantic_node_id", e.semantic_node_id}});
    }
    const std::string dump = nlohmann::json{
        {"catalog_id", catalog.catalog_id}, {"catalog_revision", catalog.revision}, {"catalog_sha256", catalog.catalog_sha256},
        {"module_name", opts.module_name}, {"native_skill_flow_sha256", prog.native_skill_flow_sha256}, {"policy_version", prog.policy_version},
        {"program_id", opts.program_id}, {"recipe_content_hash", prog.recipe_content_hash}, {"schema", "teaching-draft-binding/1.0"},
        {"semantic_sha256", prog.semantic_flow.semantic_sha256}, {"source_map", std::move(sm)},
        {"world_id", world.world_id}, {"world_revision", world.revision}, {"world_sha256", world.world_sha256}
    }.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
    return planning::ComputeSha256Hex(dump.data(), dump.size());
}

SemanticResolveStatus LowerVerifiedFlowCore(
    const ParsedSemanticSkillFlow& flow, const planning::TeachingWorldSnapshot& world,
    const planning::TeachingSkillCatalog& catalog, const planning::TeachingApprovedAssets& assets,
    const SemanticLoweringOptions& options, LoweredTeachingProgram& out_program, std::string* out_detail) {
    nlohmann::json native_nodes = nlohmann::json::array();
    std::vector<std::pair<std::string, std::string>> emitted_map;
    std::vector<std::string> used_recipes;
    for (const auto& grp : flow.groups) {
        planning::TeachingApprovedRecipeEntry recipe_entry{};
        if (planning::ResolveSeamExactRecipe(world, assets, grp.seam_id, grp.recipe_id, recipe_entry) != planning::TeachingCatalogStatus::OK)
            return SetFail(SemanticResolveStatus::REFERENCE_INVALID, "unapproved_seam_recipe", out_detail);
        const auto* entry_pose = planning::FindApprovedPose(assets, grp.entry_pose_ref);
        const auto* exit_pose = planning::FindApprovedPose(assets, grp.exit_pose_ref);
        const auto* seam_path = planning::FindApprovedPath(assets, grp.path_ref);
        if (entry_pose == nullptr || exit_pose == nullptr || seam_path == nullptr)
            return SetFail(SemanticResolveStatus::REFERENCE_INVALID, "missing_approved_pose_or_path", out_detail);

        std::array<double, 16> T_base_frame{};
        std::array<double, 6> entry_base{}, exit_base{};
        if (!ComputeFrameToBaseTransform(world, grp.frame_id, T_base_frame) ||
            !TransformPoseToBase(T_base_frame, entry_pose->xyz_rpy_mm_rad, entry_base) ||
            !TransformPoseToBase(T_base_frame, exit_pose->xyz_rpy_mm_rad, exit_base)) {
            return SetFail(SemanticResolveStatus::LOWERING_ERROR, "pose_transform_to_base_failed", out_detail);
        }
        if (!RegisterNativeId(emitted_map, grp.entry_node_id, grp.entry_node_id))
            return SetFail(SemanticResolveStatus::LOWERING_ERROR, "duplicate_or_oversized_entry_native_id", out_detail);
        native_nodes.push_back(MakeNativeLinNode(grp.entry_node_id, entry_base, entry_pose->approach_speed_mm_s));

        const std::string arc_on_id = grp.follow_node_id + "_on";
        if (!RegisterNativeId(emitted_map, arc_on_id, grp.follow_node_id))
            return SetFail(SemanticResolveStatus::LOWERING_ERROR, "duplicate_or_oversized_arc_on_id", out_detail);
        native_nodes.push_back(MakeNativeArcNode(arc_on_id, "arc_start", recipe_entry.recipe.recipe_id));

        for (std::size_t wi = 1u; wi < seam_path->waypoints_xyz_rpy_mm_rad.size(); ++wi) {
            char suffix[16]{}; std::snprintf(suffix, sizeof(suffix), "_%03u", static_cast<unsigned>(wi));
            const std::string seg_id = grp.follow_node_id + suffix;
            std::array<double, 6> wp_base{};
            if (!RegisterNativeId(emitted_map, seg_id, grp.follow_node_id))
                return SetFail(SemanticResolveStatus::LOWERING_ERROR, "duplicate_or_oversized_seam_segment_id", out_detail);
            if (!TransformPoseToBase(T_base_frame, seam_path->waypoints_xyz_rpy_mm_rad[wi], wp_base))
                return SetFail(SemanticResolveStatus::LOWERING_ERROR, "waypoint_transform_to_base_failed", out_detail);
            native_nodes.push_back(MakeNativeLinNode(seg_id, wp_base, recipe_entry.recipe.travel_speed_mm_s));
        }

        const std::string arc_off_id = grp.follow_node_id + "_off";
        if (!RegisterNativeId(emitted_map, arc_off_id, grp.follow_node_id))
            return SetFail(SemanticResolveStatus::LOWERING_ERROR, "duplicate_or_oversized_arc_off_id", out_detail);
        native_nodes.push_back(MakeNativeArcNode(arc_off_id, "arc_end", recipe_entry.recipe.recipe_id));

        if (!RegisterNativeId(emitted_map, grp.exit_node_id, grp.exit_node_id))
            return SetFail(SemanticResolveStatus::LOWERING_ERROR, "duplicate_or_oversized_exit_native_id", out_detail);
        native_nodes.push_back(MakeNativeLinNode(grp.exit_node_id, exit_base, exit_pose->approach_speed_mm_s));
        used_recipes.push_back(recipe_entry.recipe.recipe_id);
    }

    std::sort(used_recipes.begin(), used_recipes.end());
    used_recipes.erase(std::unique(used_recipes.begin(), used_recipes.end()), used_recipes.end());
    const std::string raw_native = nlohmann::json{{"module_name", options.module_name}, {"nodes", std::move(native_nodes)},
                                                  {"program_id", options.program_id}, {"schema_version", kNativeSkillFlowSchemaV10}}
                                       .dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);

    LoweredTeachingProgram prog{};
    prog.semantic_flow = flow;
    prog.policy_version = options.policy_version;
    prog.resolved_recipe_ids = std::move(used_recipes);
    if (!planning::CanonicalizeSkillFlowJson(raw_native, prog.native_skill_flow_json, prog.native_skill_flow_sha256))
        return SetFail(SemanticResolveStatus::LOWERING_ERROR, "native_skill_flow_canonicalize_failed", out_detail);
    if (planning::ComputeResolvedRecipeSetHash(assets, prog.resolved_recipe_ids, prog.recipe_content_hash) != planning::TeachingCatalogStatus::OK)
        return SetFail(SemanticResolveStatus::LOWERING_ERROR, "recipe_content_hash_failed", out_detail);

    CompileDiagnostic cdiag{};
    if (CompileSkillFlowToBurstIr(prog.native_skill_flow_json, prog.burst_ir, &cdiag) != CompileStatus::OK)
        return SetFail(SemanticResolveStatus::LOWERING_ERROR, "native_skill_flow_compile_failed", out_detail);

    prog.source_map.reserve(emitted_map.size());
    auto map_next = [&](std::string_view nid, std::size_t bi, std::size_t si, bool is_wb) -> bool {
        const std::size_t idx = prog.source_map.size();
        if (nid.empty() || idx >= emitted_map.size() || emitted_map[idx].first != nid) return false;
        prog.source_map.push_back({std::string(nid), emitted_map[idx].second, static_cast<uint32_t>(bi), static_cast<uint32_t>(si), is_wb});
        return true;
    };
    for (std::size_t bi = 0u; bi < prog.burst_ir.blocks.size(); ++bi) {
        const auto& blk = prog.burst_ir.blocks[bi];
        if (blk.kind == IrBlockKind::MOTION_BURST) {
            for (std::size_t si = 0u; si < blk.motion_segments.size(); ++si)
                if (!map_next(SpanNodeIdView(blk.motion_segments[si].span), bi, si, false))
                    return SetFail(SemanticResolveStatus::LOWERING_ERROR, "compiled_motion_span_unmapped", out_detail);
        } else if (blk.kind == IrBlockKind::WELD_BARRIER) {
            if (!map_next(SpanNodeIdView(blk.weld.span), bi, 0u, true))
                return SetFail(SemanticResolveStatus::LOWERING_ERROR, "compiled_weld_span_unmapped", out_detail);
        } else {
            return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "forbidden_ir_block_kind", out_detail);
        }
    }
    if (prog.source_map.size() != emitted_map.size()) return SetFail(SemanticResolveStatus::LOWERING_ERROR, "source_map_cardinality_mismatch", out_detail);
    std::string allow_det;
    if (const auto ast = VerifyLoweredNativeIrAllowlist(prog.burst_ir, prog.resolved_recipe_ids, prog.source_map, &allow_det); ast != SemanticResolveStatus::OK) {
        if (out_detail != nullptr) *out_detail = std::move(allow_det);
        return ast;
    }
    prog.draft_sha256 = ComputeDraftSha256(prog, world, catalog, options);
    if (!planning::IsValidSha256Hex64(prog.draft_sha256)) return SetFail(SemanticResolveStatus::LOWERING_ERROR, "draft_digest_computation_failed", out_detail);
    out_program = std::move(prog);
    return SemanticResolveStatus::OK;
}

}  // namespace

SemanticResolveStatus VerifyLoweredNativeIrAllowlist(
    const BurstProgramIr& ir, const std::vector<std::string>& expected_recipe_ids,
    const std::vector<SemanticSourceMapEntry>& source_map, std::string* out_detail) noexcept {
    try {
        if (out_detail != nullptr) out_detail->clear();
        if (ir.schema_version != "burst-ir/1.0" || ir.blocks.empty() || !ir.isr_subroutines.empty() || expected_recipe_ids.empty())
            return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "invalid_ir_header_or_forbidden_isr", out_detail);
        bool inside_arc = false, has_motion_in_arc = false, has_motion_outside_arc = false;
        std::string active_recipe;
        std::size_t lin_count = 0u, arc_pairs = 0u, mapped_nodes = 0u;
        auto check_map_slot = [&](std::string_view nid, std::size_t bi, std::size_t si, bool is_wb) noexcept -> bool {
            if (nid.empty() || nid.size() > kMaxNativeNodeIdBytes || !detail::IsSafeExecId(nid) || mapped_nodes >= source_map.size()) return false;
            for (std::size_t pi = 0u; pi < mapped_nodes; ++pi) if (source_map[pi].native_node_id == nid) return false;
            const auto& e = source_map[mapped_nodes];
            return e.native_node_id == nid && detail::IsValidSemanticNodeId(e.semantic_node_id) &&
                   e.block_index == static_cast<uint32_t>(bi) && e.segment_index == static_cast<uint32_t>(si) &&
                   e.is_weld_barrier == is_wb;
        };
        for (std::size_t bi = 0u; bi < ir.blocks.size(); ++bi) {
            const auto& blk = ir.blocks[bi];
            if (blk.kind == IrBlockKind::MOTION_BURST) {
                if (blk.motion_segments.empty()) return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "empty_motion_burst_block", out_detail);
                const std::string_view bnid = SpanNodeIdView(blk.span);
                const uint8_t exp_flags = inside_arc ? kSpanFlagInsideSeam : 0u;
                if (blk.span.dialect != SourceDialect::SKILL_FLOW_JSON || blk.span.flags != exp_flags || bnid.empty() || bnid != SpanNodeIdView(blk.motion_segments[0].span))
                    return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "motion_burst_block_span_mismatch", out_detail);
                for (std::size_t si = 0u; si < blk.motion_segments.size(); ++si) {
                    const auto& seg = blk.motion_segments[si];
                    if (seg.kind != MotionPrimitiveKind::LIN || seg.space != TargetSpaceKind::CARTESIAN_MM_RPY_RAD ||
                        seg.c_dis_mm != 0.0 || seg.has_weave || seg.use_rtcp || seg.has_ext_axes || seg.ex_ax_ignore_mask != 0u ||
                        !seg.triggers.empty() || !seg.recipe_id.empty() || !std::isfinite(seg.speed_mm_s) || seg.speed_mm_s <= 0.0 ||
                        !std::isfinite(seg.vel_scale) || seg.vel_scale <= 0.0 || seg.vel_scale > 1.0)
                        return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "forbidden_motion_segment_attribute", out_detail);
                    for (double v : seg.target_xyz_rpy_mm_rad) if (!std::isfinite(v)) return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "non_finite_segment_target", out_detail);
                    if (seg.span.dialect != SourceDialect::SKILL_FLOW_JSON || seg.span.flags != exp_flags || !check_map_slot(SpanNodeIdView(seg.span), bi, si, false))
                        return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "unmapped_motion_segment_span", out_detail);
                    if (inside_arc) has_motion_in_arc = true; else has_motion_outside_arc = true;
                    ++lin_count; ++mapped_nodes;
                }
            } else if (blk.kind == IrBlockKind::WELD_BARRIER) {
                if ((blk.weld.op != WeldBarrierOpKind::ARC_START && blk.weld.op != WeldBarrierOpKind::ARC_END) || blk.weld.has_inline_recipe ||
                    blk.weld.recipe_id.empty() || std::find(expected_recipe_ids.begin(), expected_recipe_ids.end(), blk.weld.recipe_id) == expected_recipe_ids.end())
                    return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "invalid_or_unapproved_weld_barrier_recipe", out_detail);
                const std::string_view wnid = SpanNodeIdView(blk.weld.span);
                if (blk.span.dialect != SourceDialect::SKILL_FLOW_JSON || blk.span.flags != kSpanFlagInsideSeam ||
                    blk.weld.span.dialect != SourceDialect::SKILL_FLOW_JSON || blk.weld.span.flags != kSpanFlagInsideSeam ||
                    wnid.empty() || wnid != SpanNodeIdView(blk.span) || !check_map_slot(wnid, bi, 0u, true))
                    return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "unmapped_weld_barrier_span", out_detail);
                if (blk.weld.op == WeldBarrierOpKind::ARC_START) {
                    if (inside_arc || !has_motion_outside_arc) return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "nested_or_unapproached_arc_start", out_detail);
                    inside_arc = true; has_motion_in_arc = false; has_motion_outside_arc = false; active_recipe = blk.weld.recipe_id;
                } else {
                    if (!inside_arc || !has_motion_in_arc || blk.weld.recipe_id != active_recipe)
                        return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "mismatched_or_empty_arc_end", out_detail);
                    inside_arc = false; has_motion_in_arc = false; has_motion_outside_arc = false; active_recipe.clear(); ++arc_pairs;
                }
                ++mapped_nodes;
            } else {
                return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "forbidden_ir_block_kind", out_detail);
            }
        }
        if (inside_arc || !has_motion_outside_arc || lin_count < 3u || arc_pairs == 0u || mapped_nodes != source_map.size())
            return SetFail(SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION, "incomplete_ir_arc_or_source_map_mismatch", out_detail);
        return SemanticResolveStatus::OK;
    } catch (...) {
        if (out_detail != nullptr) { try { *out_detail = "internal_ir_allowlist_exception"; } catch (...) { out_detail->clear(); } }
        return SemanticResolveStatus::NATIVE_IR_POLICY_VIOLATION;
    }
}

SemanticResolveStatus LowerResolvedSemanticFlow(
    const ParsedSemanticSkillFlow& resolved_flow, const planning::TeachingWorldSnapshot& world,
    const planning::TeachingSkillCatalog& catalog, const planning::TeachingApprovedAssets& assets,
    const SemanticLoweringOptions& options, LoweredTeachingProgram& out_program, std::string* out_detail) noexcept {
    try {
        ClearLoweredProgram(out_program); if (out_detail != nullptr) out_detail->clear();
        if (!detail::IsSafeExecId(options.program_id) || !detail::IsSafeExecId(options.module_name) || !IsValidPolicyVersion(options.policy_version))
            return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "invalid_lowering_options", out_detail);
        ParsedSemanticSkillFlow re_parsed{};
        const auto rst = ResolveSemanticSkillFlow(resolved_flow.canonical_semantic_json, world, catalog, assets, re_parsed, options.require_sim_phase1, out_detail);
        if (rst != SemanticResolveStatus::OK) return rst;
        if (!SameParsedFlow(resolved_flow, re_parsed)) return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "tampered_parsed_semantic_flow", out_detail);
        return LowerVerifiedFlowCore(re_parsed, world, catalog, assets, options, out_program, out_detail);
    } catch (...) {
        ClearLoweredProgram(out_program);
        if (out_detail != nullptr) { try { *out_detail = "internal_welding_lowering_exception"; } catch (...) { out_detail->clear(); } }
        return SemanticResolveStatus::LOWERING_ERROR;
    }
}

SemanticResolveStatus ResolveAndLowerSemanticSkillFlow(
    std::string_view raw_semantic_flow_json, const planning::TeachingWorldSnapshot& world,
    const planning::TeachingSkillCatalog& catalog, const planning::TeachingApprovedAssets& assets,
    const SemanticLoweringOptions& options, LoweredTeachingProgram& out_program, std::string* out_detail) noexcept {
    try {
        ClearLoweredProgram(out_program); if (out_detail != nullptr) out_detail->clear();
        if (!detail::IsSafeExecId(options.program_id) || !detail::IsSafeExecId(options.module_name) || !IsValidPolicyVersion(options.policy_version))
            return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "invalid_lowering_options", out_detail);
        ParsedSemanticSkillFlow parsed{};
        const auto rst = ResolveSemanticSkillFlow(raw_semantic_flow_json, world, catalog, assets, parsed, options.require_sim_phase1, out_detail);
        if (rst != SemanticResolveStatus::OK) return rst;
        return LowerVerifiedFlowCore(parsed, world, catalog, assets, options, out_program, out_detail);
    } catch (...) {
        ClearLoweredProgram(out_program);
        if (out_detail != nullptr) { try { *out_detail = "internal_resolve_and_lower_exception"; } catch (...) { out_detail->clear(); } }
        return SemanticResolveStatus::LOWERING_ERROR;
    }
}

std::string_view LookupSemanticNodeForNativeId(const std::vector<SemanticSourceMapEntry>& source_map, std::string_view native_node_id) noexcept {
    if (native_node_id.empty()) return {};
    for (const auto& e : source_map) if (e.native_node_id == native_node_id) return e.semantic_node_id;
    return {};
}
std::string_view LookupSemanticNodeForSpan(const std::vector<SemanticSourceMapEntry>& source_map, const SourceSpanPod& span) noexcept {
    return LookupSemanticNodeForNativeId(source_map, SpanNodeIdView(span));
}

}  // namespace robotcontroller::exec
