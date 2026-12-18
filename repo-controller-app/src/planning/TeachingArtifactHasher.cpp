// Authoritative recipe, structural scene, draft, trajectory & preview artifact hashers (AI-TEACH-01-CF07, R3).
// D1: Structural scene_geometry_hash pins nominal transforms/assets only. D2: Zero self-hash & §4.8.1 fail-closed. D3: 13/13 WeldRecipe parity.
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>
namespace robotcontroller::planning {
namespace detail {
bool IsSafeTeachingCatalogId(std::string_view s) noexcept;
TeachingHashStatus FailHash(TeachingHashStatus st, const char* msg, std::string* det) noexcept;
TeachingHashStatus FinalizeCanonicalJsonString(std::string canon, std::string& out_sha, std::string* out_canon, std::string* det) noexcept;
bool IsValidTeachingPolicyVersion(std::string_view s) noexcept;
bool IsSingularityCheckConfigured(const robotcore::safety::SafetyConfig& sc) noexcept;
bool VerifyRigidSe3Finite(const std::array<double, 16>& m, std::array<double, 16>& out_inv, TeachingHashStatus& st, const char*& err) noexcept;
}  // namespace detail
namespace {
constexpr double kClearanceSentinelMm = 1.0e9, kIsoT1LimitMmS = 250.0, kCalibMatchTol = 1.0e-9;
inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
std::string DumpStrict(const nlohmann::json& j) { return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict); }
template <std::size_t N> nlohmann::json CleanArr(const std::array<double, N>& a) { nlohmann::json j = nlohmann::json::array(); for (double v : a) j.push_back(Cz(v)); return j; }
template <typename T, typename K> std::vector<const T*> SortedPtrs(const std::vector<T>& v, K kf) { std::vector<const T*> p; p.reserve(v.size()); for (const auto& x : v) p.push_back(&x); std::sort(p.begin(), p.end(), [&](const T* a, const T* b) { return kf(*a) < kf(*b); }); return p; }
template <std::size_t N> bool SameArrTol(const std::array<double, N>& a, const std::array<double, N>& b, double tol) noexcept { for (std::size_t i = 0u; i < N; ++i) if (!std::isfinite(a[i]) || !std::isfinite(b[i]) || !(std::fabs(Cz(a[i]) - Cz(b[i])) <= tol)) return false; return true; }
std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0u; r < 4u; ++r) for (std::size_t k = 0u; k < 4u; ++k) for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    for (std::size_t i = 0u; i < 12u; ++i) c[i] = Cz(c[i]);
    return c[12] = c[13] = c[14] = 0.0, c[15] = 1.0, c;
}
const TeachingWorldFrame* FindWorldFrame(const TeachingWorldSnapshot& w, std::string_view fid) noexcept { for (const auto& f : w.frames) if (f.frame_id == fid) return &f; return nullptr; }
bool IsFrameInSubtree(const TeachingWorldSnapshot& w, std::string_view fid, std::string_view root_fid) noexcept {
    std::string_view cur = fid;
    for (std::size_t h = 0u; h <= w.frames.size(); ++h) { if (cur == root_fid) return true; if (cur == "base") return false; const auto* fr = FindWorldFrame(w, cur); if (fr == nullptr) return false; cur = fr->parent_id; }
    return false;
}
bool IsRecipeBoundToWorkpieceSeam(const TeachingWorldSnapshot& w, std::string_view wp_fid, std::string_view rid) noexcept {
    for (const auto& sm : w.seams) if (IsFrameInSubtree(w, sm.frame_id, wp_fid)) for (const auto& r : sm.approved_recipe_ids) if (r == rid) return true;
    return false;
}
bool ResolveParentToBase(const TeachingWorldSnapshot& w, std::string_view fid, std::array<double, 16>& out_tf, TeachingHashStatus& st, const char*& err) noexcept {
    std::array<double, 16> acc{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, inv{}; std::string_view cur = fid;
    for (std::size_t h = 0u; h <= w.frames.size(); ++h) {
        if (cur == "base") return detail::VerifyRigidSe3Finite(acc, inv, st, err) && (out_tf = acc, true);
        const auto* fr = FindWorldFrame(w, cur); if (fr == nullptr) return st = TeachingHashStatus::INVALID_INPUT, err = "missing_parent_frame", false;
        acc = MulSe3(fr->transform_parent_to_frame, acc); cur = fr->parent_id;
    }
    return st = TeachingHashStatus::INVALID_INPUT, err = "cyclic_frame_topology", false;
}
nlohmann::json SortedObjectsJson(const std::vector<TeachingWorldObject>& items) { nlohmann::json a = nlohmann::json::array(); for (const auto* p : SortedPtrs(items, [](const auto& x) -> const std::string& { return x.object_id; })) a.push_back({{"frame_id", p->frame_id}, {"object_id", p->object_id}, {"obstacle_id", p->obstacle_id}}); return a; }
nlohmann::json SourceMapJson(const std::vector<exec::SemanticSourceMapEntry>& smap) { nlohmann::json a = nlohmann::json::array(); for (const auto& e : smap) a.push_back({{"block_index", e.block_index}, {"is_weld_barrier", e.is_weld_barrier}, {"native_node_id", e.native_node_id}, {"segment_index", e.segment_index}, {"semantic_node_id", e.semantic_node_id}}); return a; }
bool ParseSpanId(const exec::SourceSpanPod& sp, std::string_view& out_id) noexcept { std::size_t n = 0u; while (n < sizeof(sp.node_id) && sp.node_id[n] != '\0') ++n; return n < sizeof(sp.node_id) && (out_id = std::string_view(sp.node_id, n), out_id.empty() || detail::IsSafeTeachingCatalogId(out_id)); }
bool SameSpan(const exec::SourceSpanPod& a, const exec::SourceSpanPod& b) noexcept { std::string_view ia, ib; return a.module_id == b.module_id && a.line_no == b.line_no && a.col_no == b.col_no && a.dialect == b.dialect && a.flags == b.flags && ParseSpanId(a, ia) && ParseSpanId(b, ib) && ia == ib; }
bool SameRestrictedBurstIr(const exec::BurstProgramIr& a, const exec::BurstProgramIr& b) noexcept {
    if (a.schema_version != b.schema_version || a.program_id != b.program_id || a.module_table != b.module_table || a.blocks.size() != b.blocks.size() || !a.isr_subroutines.empty() || !b.isr_subroutines.empty()) return false;
    for (std::size_t i = 0u; i < a.blocks.size(); ++i) {
        const auto &ba = a.blocks[i], &bb = b.blocks[i];
        if (ba.kind != bb.kind || !SameSpan(ba.span, bb.span)) return false;
        if (ba.kind == exec::IrBlockKind::MOTION_BURST) {
            if (!ba.weld.recipe_id.empty() || ba.weld.has_inline_recipe || ba.motion_segments.size() != bb.motion_segments.size()) return false;
            for (std::size_t j = 0u; j < ba.motion_segments.size(); ++j) {
                const auto &sa = ba.motion_segments[j], &sb = bb.motion_segments[j];
                if (sa.kind != sb.kind || sa.space != sb.space || !SameArrTol(sa.target_q_rad, sb.target_q_rad, 0.0) || !SameArrTol(sa.target_xyz_rpy_mm_rad, sb.target_xyz_rpy_mm_rad, 0.0) || !SameArrTol(sa.aux_xyz_rpy_mm_rad, sb.aux_xyz_rpy_mm_rad, 0.0) ||
                    Cz(sa.speed_mm_s) != Cz(sb.speed_mm_s) || Cz(sa.vel_scale) != Cz(sb.vel_scale) || sa.weave.pattern != sb.weave.pattern || !SameArrTol(sa.weave.lateral_dir_base, sb.weave.lateral_dir_base, 0.0) ||
                    !std::isfinite(sa.weave.amplitude_mm) || Cz(sa.weave.amplitude_mm) != Cz(sb.weave.amplitude_mm) || !std::isfinite(sa.weave.wavelength_mm) || Cz(sa.weave.wavelength_mm) != Cz(sb.weave.wavelength_mm) || !std::isfinite(sa.weave.figure8_ratio) || Cz(sa.weave.figure8_ratio) != Cz(sb.weave.figure8_ratio) || !SameSpan(sa.span, sb.span)) return false;
            }
        } else if (ba.kind == exec::IrBlockKind::WELD_BARRIER) { if (!ba.motion_segments.empty() || !bb.motion_segments.empty() || ba.weld.op != bb.weld.op || ba.weld.recipe_id != bb.weld.recipe_id || ba.weld.has_inline_recipe != bb.weld.has_inline_recipe || !SameSpan(ba.weld.span, bb.weld.span)) return false; }
        else return false;
    }
    return true;
}
struct LeBinBuf {
    std::vector<uint8_t> b;
    void Raw(const void* p, std::size_t n) { const std::size_t o = b.size(); b.resize(o + n); if (n > 0u) std::memcpy(b.data() + o, p, n); }
    void U8(uint8_t v) { b.push_back(v); }
    void U16(uint16_t v) { const uint8_t d[2] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8u)}; Raw(d, 2u); }
    void U32(uint32_t v) { const uint8_t d[4] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8u), static_cast<uint8_t>(v >> 16u), static_cast<uint8_t>(v >> 24u)}; Raw(d, 4u); }
    void U64(uint64_t v) { uint8_t d[8]; for (unsigned i = 0u; i < 8u; ++i) d[i] = static_cast<uint8_t>(v >> (8u * i)); Raw(d, 8u); }
    void Str(std::string_view s) { U32(static_cast<uint32_t>(s.size())); if (!s.empty()) Raw(s.data(), s.size()); }
};
TeachingCalibrationHashInput MakeNominalCalibFromContext(const exec::TeachingPreviewContext& ctx) {
    return {ctx.tool.tcp_id, ctx.tool.frame_id, ctx.pins.tcp_revision, ctx.tool.tcp_xyz_mm, ctx.tool.tcp_rpy_rad, "base", 1ULL, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, ctx.pins.workpiece_frame_id, ctx.pins.workpiece_frame_revision, ctx.nominal_T_base_workpiece, ctx.pins.sensor_calibration_id, ctx.pins.sensor_calib_revision, {}};
}
bool CalibMatchesContext(const TeachingCalibrationHashInput& c, const exec::TeachingPreviewContext& ctx) noexcept {
    return c.tcp_id == ctx.tool.tcp_id && c.tcp_frame_id == ctx.tool.frame_id && c.tcp_revision == ctx.pins.tcp_revision && SameArrTol(c.tcp_xyz_mm, ctx.tool.tcp_xyz_mm, kCalibMatchTol) && SameArrTol(c.tcp_rpy_rad, ctx.tool.tcp_rpy_rad, kCalibMatchTol) &&
           c.workpiece_frame_id == ctx.pins.workpiece_frame_id && c.workpiece_frame_revision == ctx.pins.workpiece_frame_revision && SameArrTol(c.nominal_T_base_workpiece, ctx.nominal_T_base_workpiece, kCalibMatchTol) &&
           c.sensor_calibration_id == ctx.pins.sensor_calibration_id && c.sensor_calib_revision == ctx.pins.sensor_calib_revision;
}
TeachingHashStatus ComputeSceneGeomVerified(const TeachingWorldSnapshot& world, const TeachingApprovedAssets& assets, std::string_view wp_fid, const std::array<double, 16>& nom_T_bp_wp, std::string& out_sha, std::string* out_canon, std::string* det) {
    auto fail = [&](TeachingHashStatus s, const char* m) noexcept { out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); return detail::FailHash(s, m, det); };
    if (!detail::IsSafeTeachingCatalogId(wp_fid) || wp_fid == "base") return fail(TeachingHashStatus::INVALID_INPUT, "invalid_workpiece_frame_id");
    const auto* wp_fr = FindWorldFrame(world, wp_fid); if (wp_fr == nullptr) return fail(TeachingHashStatus::INVALID_INPUT, "workpiece_frame_missing_in_world");
    std::array<double, 16> inv_nom{}, t_parent_wp_nom{}; TeachingHashStatus mst = TeachingHashStatus::OK; const char* merr = nullptr;
    if (!detail::VerifyRigidSe3Finite(nom_T_bp_wp, inv_nom, mst, merr)) return fail(mst, merr);
    if (wp_fr->parent_id == "base") { for (std::size_t k = 0u; k < 16u; ++k) t_parent_wp_nom[k] = Cz(nom_T_bp_wp[k]); }
    else {
        std::array<double, 16> t_bp{}, inv_bp{}, inv_loc{};
        if (!ResolveParentToBase(world, wp_fr->parent_id, t_bp, mst, merr) || !detail::VerifyRigidSe3Finite(t_bp, inv_bp, mst, merr)) return fail(mst, merr);
        t_parent_wp_nom = MulSe3(inv_bp, nom_T_bp_wp); if (!detail::VerifyRigidSe3Finite(t_parent_wp_nom, inv_loc, mst, merr)) return fail(mst, merr);
    }
    for (const auto& fx : world.fixtures) if (IsFrameInSubtree(world, fx.frame_id, wp_fid)) return fail(TeachingHashStatus::POLICY_VIOLATION, "fixture_attached_to_workpiece_frame");
    for (const auto& cl : world.clamps) if (IsFrameInSubtree(world, cl.frame_id, wp_fid)) return fail(TeachingHashStatus::POLICY_VIOLATION, "clamp_attached_to_workpiece_frame");
    std::size_t wp_obs = 0u, wp_objs = 0u;
    for (const auto& o : world.obstacles) {
        if (o.kind != "workpiece") { if (IsFrameInSubtree(world, o.frame_id, wp_fid)) return fail(TeachingHashStatus::POLICY_VIOLATION, "fixed_obstacle_attached_to_workpiece_frame"); }
        else { if (o.frame_id == "base") return fail(TeachingHashStatus::POLICY_VIOLATION, "workpiece_obstacle_attached_to_base"); if (IsFrameInSubtree(world, o.frame_id, wp_fid)) ++wp_obs; }
    }
    for (const auto& wp : world.workpieces) { if (wp.frame_id == "base") return fail(TeachingHashStatus::POLICY_VIOLATION, "workpiece_attached_to_base"); if (IsFrameInSubtree(world, wp.frame_id, wp_fid)) ++wp_objs; }
    if (wp_obs == 0u || wp_objs == 0u) return fail(TeachingHashStatus::INVALID_INPUT, "no_workpiece_geometry_under_workpiece_frame");
    nlohmann::json fj = nlohmann::json::array(), oj = nlohmann::json::array(), smj = nlohmann::json::array(), poses_j = nlohmann::json::array(), paths_j = nlohmann::json::array();
    for (const auto* f : SortedPtrs(world.frames, [](const auto& x) -> const std::string& { return x.frame_id; })) fj.push_back({{"frame_id", f->frame_id}, {"parent_id", f->parent_id}, {"transform_parent_to_frame", CleanArr((f->frame_id == wp_fid) ? t_parent_wp_nom : f->transform_parent_to_frame)}});
    for (const auto* o : SortedPtrs(world.obstacles, [](const auto& x) -> const std::string& { return x.obstacle_id; })) oj.push_back({{"center_mm", CleanArr(o->center_mm)}, {"frame_id", o->frame_id}, {"half_extents_mm", CleanArr(o->half_extents_mm)}, {"kind", o->kind}, {"obstacle_id", o->obstacle_id}, {"quat_wxyz", CleanArr(o->quat_wxyz)}});
    for (const auto* s : SortedPtrs(world.seams, [](const auto& x) -> const std::string& { return x.seam_id; })) { std::vector<std::string> rids = s->approved_recipe_ids; std::sort(rids.begin(), rids.end()); rids.erase(std::unique(rids.begin(), rids.end()), rids.end()); smj.push_back({{"approved_recipe_ids", std::move(rids)}, {"entry_pose_ref", s->entry_pose_ref}, {"exit_pose_ref", s->exit_pose_ref}, {"frame_id", s->frame_id}, {"path_ref", s->path_ref}, {"seam_id", s->seam_id}, {"workpiece_id", s->workpiece_id}}); }
    for (const auto* p : SortedPtrs(assets.poses, [](const auto& x) -> const std::string& { return x.pose_id; })) poses_j.push_back({{"approach_speed_mm_s", Cz(p->approach_speed_mm_s)}, {"frame_id", p->frame_id}, {"pose_id", p->pose_id}, {"xyz_rpy_mm_rad", CleanArr(p->xyz_rpy_mm_rad)}});
    for (const auto* pt : SortedPtrs(assets.paths, [](const auto& x) -> const std::string& { return x.path_id; })) { nlohmann::json wps = nlohmann::json::array(); for (const auto& w : pt->waypoints_xyz_rpy_mm_rad) wps.push_back(CleanArr(w)); paths_j.push_back({{"frame_id", pt->frame_id}, {"path_id", pt->path_id}, {"waypoints_xyz_rpy_mm_rad", std::move(wps)}}); }
    const nlohmann::json root{{"approved_paths", std::move(paths_j)}, {"approved_poses", std::move(poses_j)}, {"clamps", SortedObjectsJson(world.clamps)}, {"fixtures", SortedObjectsJson(world.fixtures)}, {"frames", std::move(fj)}, {"nominal_T_base_workpiece", CleanArr(nom_T_bp_wp)}, {"obstacles", std::move(oj)}, {"schema", "teaching-structural-scene-geometry/1.0"}, {"seams", std::move(smj)}, {"workpiece_frame_id", std::string(wp_fid)}, {"workpieces", SortedObjectsJson(world.workpieces)}};
    return detail::FinalizeCanonicalJsonString(DumpStrict(root), out_sha, out_canon, det);
}
}  // namespace

TeachingHashStatus ComputeTeachingRecipeContentHash(const std::vector<welding::WeldRecipe>& recipes, std::string& out_sha, std::string* out_canon, const robotcore::safety::SafetyConfig* opt_sc, std::string* det) noexcept {
    auto fail = [&](TeachingHashStatus s, const char* m) noexcept { out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); return detail::FailHash(s, m, det); };
    try {
        out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); if (det != nullptr) det->clear();
        if (recipes.empty() || recipes.size() > kMaxApprovedRecipes) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_recipe_count");
        struct Item { std::string id, canon; }; std::vector<Item> items; items.reserve(recipes.size());
        for (const auto& r : recipes) {
            const double ds[6] = {r.wire_feed_mm_min, r.voltage_v, r.current_a, r.travel_speed_mm_s, r.crater_wire_feed_mm_min, r.crater_voltage_v};
            for (double v : ds) if (!std::isfinite(v)) return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "non_finite_recipe_field");
            std::string isha, ican; const auto cst = ComputeCanonicalWeldRecipeHash(r, isha, &ican, opt_sc);
            if (cst == TeachingCatalogStatus::SAFETY_LIMIT_EXCEEDED) return fail(TeachingHashStatus::POLICY_VIOLATION, "recipe_exceeds_safety_limits");
            if (cst != TeachingCatalogStatus::OK || !IsValidTeachingSha256Hex64(isha)) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_weld_recipe");
            items.push_back({r.recipe_id, std::move(ican)});
        }
        std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return (a.id != b.id) ? (a.id < b.id) : (a.canon < b.canon); });
        std::string dump; dump.reserve(items.size() * 280u + 48u); dump.append("{\"recipes\":[");
        bool first = true;
        for (std::size_t i = 0u; i < items.size(); ++i) {
            if (i > 0u && items[i].id == items[i - 1u].id) { if (items[i].canon != items[i - 1u].canon) return fail(TeachingHashStatus::DUPLICATE_KEY, "conflicting_duplicate_recipe_id"); continue; }
            if (!first) dump.push_back(',');
            first = false; dump.append(items[i].canon);
        }
        return dump.append("],\"schema\":\"teaching-recipe-set/1.0\"}"), detail::FinalizeCanonicalJsonString(std::move(dump), out_sha, out_canon, det);
    } catch (...) { return fail(TeachingHashStatus::INVALID_INPUT, "internal_recipe_hash_exception"); }
}

TeachingHashStatus ComputeTeachingSceneGeometryHash(const TeachingWorldSnapshot& world, const TeachingApprovedAssets& assets, std::string_view wp_fid, const std::array<double, 16>& nom_T_bp_wp, std::string& out_sha, std::string* out_canon, std::string* det) noexcept {
    try {
        const std::string wp_id(wp_fid);
        if (VerifyWorldAssetBindings(world, assets) != TeachingCatalogStatus::OK) return out_sha.clear(), (out_canon != nullptr ? out_canon->clear() : void()), detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "world_or_assets_integrity_failed", det);
        const auto st = ComputeSceneGeomVerified(world, assets, wp_id, nom_T_bp_wp, out_sha, out_canon, det);
        if (st == TeachingHashStatus::OK && det != nullptr) det->clear();
        return st;
    } catch (...) { out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "internal_scene_geometry_hash_exception", det); }
}
TeachingHashStatus ComputeTeachingDraftSha256(const exec::LoweredTeachingProgram& prog, const TeachingWorldSnapshot& world, const TeachingSkillCatalog& catalog, const TeachingApprovedAssets& assets, std::string& out_sha, std::string* out_canon, std::string* det) noexcept {
    auto fail = [&](TeachingHashStatus s, const char* m) noexcept { out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); return detail::FailHash(s, m, det); };
    try {
        if (!VerifyTeachingSkillCatalogIntegrity(catalog) || VerifyWorldAssetBindings(world, assets) != TeachingCatalogStatus::OK) return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "draft_context_integrity_failed");
        const auto& sf = prog.semantic_flow;
        if (sf.world_id != world.world_id || sf.world_revision != world.revision || sf.catalog_id != catalog.catalog_id || sf.catalog_revision != catalog.revision || !detail::IsValidTeachingPolicyVersion(prog.policy_version)) return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "draft_world_or_catalog_pin_mismatch");
        std::string sem_c, sem_sha, nat_c, nat_sha, rec_sha;
        if (CanonicalizeTeachingJsonStrict(sf.canonical_semantic_json, sem_c, &sem_sha) != TeachingHashStatus::OK || sem_c != sf.canonical_semantic_json || sem_sha != sf.semantic_sha256) return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "semantic_flow_digest_mismatch");
        if (ComputeTeachingNativeSkillFlowHash(prog.native_skill_flow_json, nat_c, nat_sha) != TeachingHashStatus::OK || nat_c != prog.native_skill_flow_json || nat_sha != prog.native_skill_flow_sha256) return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "native_skill_flow_digest_mismatch");
        const auto ndoc = nlohmann::json::parse(nat_c, nullptr, false);
        if (ndoc.is_discarded() || !ndoc.is_object() || !ndoc.contains("program_id") || !ndoc["program_id"].is_string() || !ndoc.contains("module_name") || !ndoc["module_name"].is_string()) return fail(TeachingHashStatus::INVALID_INPUT, "native_skill_flow_missing_program_or_module");
        const std::string pid = ndoc["program_id"].get<std::string>(), mod = ndoc["module_name"].get<std::string>();
        if (!detail::IsSafeTeachingCatalogId(pid) || !detail::IsSafeTeachingCatalogId(mod) || ComputeResolvedRecipeSetHash(assets, prog.resolved_recipe_ids, rec_sha) != TeachingCatalogStatus::OK || rec_sha != prog.recipe_content_hash || exec::VerifyLoweredNativeIrAllowlist(prog.burst_ir, prog.resolved_recipe_ids, prog.source_map) != exec::SemanticResolveStatus::OK)
            return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "draft_recipe_or_ir_allowlist_mismatch");
        exec::LoweredTeachingProgram rebuilt{};
        if (exec::LowerResolvedSemanticFlow(sf, world, catalog, assets, {pid, mod, prog.policy_version, true}, rebuilt) != exec::SemanticResolveStatus::OK || rebuilt.native_skill_flow_sha256 != nat_sha ||
            rebuilt.recipe_content_hash != rec_sha || rebuilt.resolved_recipe_ids != prog.resolved_recipe_ids || SourceMapJson(rebuilt.source_map) != SourceMapJson(prog.source_map) || !SameRestrictedBurstIr(prog.burst_ir, rebuilt.burst_ir))
            return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "draft_lowering_or_ir_tampered");
        const nlohmann::json root{{"catalog_id", catalog.catalog_id}, {"catalog_revision", catalog.revision}, {"catalog_sha256", catalog.catalog_sha256}, {"module_name", mod}, {"native_skill_flow_sha256", nat_sha}, {"policy_version", prog.policy_version}, {"program_id", pid}, {"recipe_content_hash", rec_sha}, {"schema", "teaching-draft-binding/1.0"}, {"semantic_sha256", sem_sha}, {"source_map", SourceMapJson(prog.source_map)}, {"world_id", world.world_id}, {"world_revision", world.revision}, {"world_sha256", world.world_sha256}};
        std::string sha, canon = DumpStrict(root);
        if (const auto fst = detail::FinalizeCanonicalJsonString(canon, sha, nullptr, det); fst != TeachingHashStatus::OK) return out_sha.clear(), (out_canon != nullptr ? out_canon->clear() : void()), fst;
        if (sha != rebuilt.draft_sha256 || (!prog.draft_sha256.empty() && sha != prog.draft_sha256)) return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "draft_sha256_mismatch");
        out_sha = std::move(sha); if (out_canon != nullptr) *out_canon = std::move(canon); if (det != nullptr) det->clear();
        return TeachingHashStatus::OK;
    } catch (...) { return fail(TeachingHashStatus::INVALID_INPUT, "internal_draft_hash_exception"); }
}

static_assert(sizeof(double) == 8u && std::numeric_limits<double>::is_iec559, "IEEE-754 binary64 required");
TeachingHashStatus ComputeTeachingTrajectoryDigest(const std::vector<exec::BurstTrajectorySamplePod>& samples, const std::vector<exec::TeachingSimulationTimelineMarker>* markers, std::string& out_sha, std::string* det) noexcept {
    try {
        out_sha.clear(); if (det != nullptr) det->clear();
        if (samples.empty()) return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "empty_trajectory_samples", det);
        LeBinBuf buf; buf.b.reserve(64u + samples.size() * 320u); buf.Str("teaching-trajectory-digest/1.0"); buf.U64(static_cast<uint64_t>(samples.size()));
        for (const auto& s : samples) {
            uint64_t nz_mask = 0ULL; uint8_t row[34u * 8u]{}; std::size_t off = 0u;
            auto put = [&](unsigned bit, double v) noexcept -> bool {
                if (!std::isfinite(v)) return false;
                const double z = Cz(v); uint64_t bits = 0ULL; std::memcpy(&bits, &z, 8u);
                if (bits != 0ULL) { nz_mask |= (1ULL << bit); for (unsigned k = 0u; k < 8u; ++k) row[off + k] = static_cast<uint8_t>(bits >> (8u * k)); off += 8u; }
                return true;
            };
            for (std::size_t i = 0u; i < 11u; ++i)
                if (!put(static_cast<unsigned>(i * 3u), s.q_rad[i]) || !put(static_cast<unsigned>(i * 3u + 1u), s.qd_rad_s[i]) || !put(static_cast<unsigned>(i * 3u + 2u), s.qdd_rad_s2[i]))
                    return detail::FailHash(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "non_finite_trajectory_sample", det);
            std::string_view nid;
            if (!put(33u, s.path_s_mm)) return detail::FailHash(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "non_finite_sample_path_s", det);
            if (!ParseSpanId(s.span, nid)) return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "invalid_sample_span_node_id", det);
            buf.U64(nz_mask); if (off > 0u) buf.Raw(row, off);
            buf.U64(s.trigger_set_mask64); buf.U64(s.trigger_clr_mask64); buf.U16(static_cast<uint16_t>(s.arc_switch_idx));
            buf.U32(s.span.module_id); buf.U32(s.span.line_no); buf.U16(s.span.col_no); buf.U8(static_cast<uint8_t>(s.span.dialect)); buf.U8(s.span.flags); buf.Str(nid);
        }
        buf.U64(static_cast<uint64_t>(markers != nullptr ? markers->size() : 0u));
        if (markers != nullptr) {
            uint64_t prev_idx = 0ULL;
            for (const auto& m : *markers) {
                const uint8_t k = static_cast<uint8_t>(m.kind);
                if (k > static_cast<uint8_t>(exec::SimulationMarkerKind::ARC_END_MARKER) || m.sample_index > static_cast<uint64_t>(samples.size()) || m.sample_index < prev_idx ||
                    !detail::IsSafeTeachingCatalogId(m.recipe_id) || !detail::IsSafeTeachingCatalogId(m.native_node_id) || (!m.semantic_node_id.empty() && !detail::IsSafeTeachingCatalogId(m.semantic_node_id)))
                    return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "invalid_simulation_timeline_marker", det);
                prev_idx = m.sample_index; buf.U32(m.block_index); buf.U64(m.sample_index); buf.U8(k); buf.Str(m.recipe_id); buf.Str(m.native_node_id); buf.Str(m.semantic_node_id);
            }
        }
        std::string sha = ComputeSha256Hex(buf.b.data(), buf.b.size());
        return IsValidTeachingSha256Hex64(sha) ? (out_sha = std::move(sha), TeachingHashStatus::OK) : detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "trajectory_digest_failed", det);
    } catch (...) { return out_sha.clear(), detail::FailHash(TeachingHashStatus::INVALID_INPUT, "internal_trajectory_digest_exception", det); }
}

TeachingHashStatus BuildTeachingExecutionPins(const exec::TeachingPreviewContext& ctx, const std::vector<std::string>& resolved_rids, TeachingExecutionPins& out_pins, const TeachingCalibrationHashInput* opt_calib, const TeachingVerificationPolicyExtras& pex, std::string* det) noexcept {
    try {
        out_pins = {}; if (det != nullptr) det->clear();
        std::string idet;
        if (!exec::VerifyTeachingPreviewContextIntegrity(ctx, &idet) || ctx.world == nullptr || ctx.catalog == nullptr || !VerifyTeachingSkillCatalogIntegrity(*ctx.catalog) ||
            ctx.assets == nullptr || VerifyWorldAssetBindings(*ctx.world, *ctx.assets) != TeachingCatalogStatus::OK)
            return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "preview_context_or_child_integrity_failed", det);
        if (resolved_rids.empty() || resolved_rids.size() > kMaxApprovedRecipes) return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "invalid_resolved_recipe_id_count", det);
        std::vector<welding::WeldRecipe> resolved; resolved.reserve(resolved_rids.size());
        for (const auto& rid : resolved_rids) {
            const auto* re = FindApprovedRecipe(*ctx.assets, rid);
            if (re == nullptr || !IsRecipeBoundToWorkpieceSeam(*ctx.world, ctx.pins.workpiece_frame_id, rid)) return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "resolved_recipe_not_approved_or_unbound", det);
            resolved.push_back(re->recipe);
        }
        TeachingExecutionPins built{}; built.skill_catalog_hash = ctx.catalog->catalog_sha256; built.execution_backend = kTeachingArtifactBackendSimOnly;
        if (const auto st = ComputeTeachingRecipeContentHash(resolved, built.recipe_content_hash, nullptr, &ctx.package.safety, det); st != TeachingHashStatus::OK) return st;
        if (const auto st = ComputeSceneGeomVerified(*ctx.world, *ctx.assets, ctx.pins.workpiece_frame_id, ctx.nominal_T_base_workpiece, built.scene_geometry_hash, nullptr, det); st != TeachingHashStatus::OK) return st;
        if (const auto st = ComputeTeachingRobotPackageHash(ctx.package, ctx.collision_policy, built.robot_package_hash, nullptr, det); st != TeachingHashStatus::OK) return st;
        if (const auto st = ComputeTeachingVerificationPolicyHash(ctx, pex, built.verification_policy_hash, nullptr, det); st != TeachingHashStatus::OK) return st;
        const TeachingCalibrationHashInput calib = (opt_calib != nullptr) ? *opt_calib : MakeNominalCalibFromContext(ctx);
        if (opt_calib != nullptr && !CalibMatchesContext(calib, ctx)) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "calibration_input_context_mismatch", det);
        if (const auto st = ComputeTeachingCalibrationContentHash(calib, built.calibration_content_hash, nullptr, det); st != TeachingHashStatus::OK) return st;
        return VerifyTeachingExecutionPinsMatch(built, built, det) == TeachingHashStatus::OK ? (out_pins = std::move(built), TeachingHashStatus::OK) : TeachingHashStatus::INTEGRITY_MISMATCH;
    } catch (...) { return out_pins = {}, detail::FailHash(TeachingHashStatus::INVALID_INPUT, "internal_build_pins_exception", det); }
}

TeachingHashStatus VerifyTeachingExecutionPinsMatch(const TeachingExecutionPins& exp, const TeachingExecutionPins& act, std::string* out_field) noexcept {
    if (out_field != nullptr) out_field->clear();
    const struct { const char* name; const std::string *e, *a; } kFields[6] = {
        {"scene_geometry_hash", &exp.scene_geometry_hash, &act.scene_geometry_hash}, {"recipe_content_hash", &exp.recipe_content_hash, &act.recipe_content_hash},
        {"robot_package_hash", &exp.robot_package_hash, &act.robot_package_hash}, {"skill_catalog_hash", &exp.skill_catalog_hash, &act.skill_catalog_hash},
        {"verification_policy_hash", &exp.verification_policy_hash, &act.verification_policy_hash}, {"calibration_content_hash", &exp.calibration_content_hash, &act.calibration_content_hash}
    };
    for (const auto& f : kFields) if (!IsValidTeachingSha256Hex64(*f.e) || !IsValidTeachingSha256Hex64(*f.a)) return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "malformed_execution_pin_hash", out_field);
    if (exp.execution_backend != kTeachingArtifactBackendSimOnly || act.execution_backend != kTeachingArtifactBackendSimOnly) return detail::FailHash(TeachingHashStatus::POLICY_VIOLATION, "execution_backend", out_field);
    for (const auto& f : kFields) if (*f.e != *f.a) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, f.name, out_field);
    return TeachingHashStatus::OK;
}

TeachingHashStatus ComputeTeachingPreviewHash(const TeachingPreviewHashInput& in, TeachingPreviewHashResult& out_res, std::string* out_pre, std::string* det) noexcept {
    try {
        const bool has_exp_pins = (in.optional_expected_pins != nullptr);
        const TeachingExecutionPins exp_pins = has_exp_pins ? *in.optional_expected_pins : TeachingExecutionPins{};
        out_res = {}; if (out_pre != nullptr) out_pre->clear(); if (det != nullptr) det->clear();
        if (in.context == nullptr || in.lowered_program == nullptr || in.preflight == nullptr || in.envelope == nullptr) return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "null_preview_hash_input", det);
        const auto &ctx = *in.context; const auto &prog = *in.lowered_program; const auto &pf = *in.preflight; const auto &env = *in.envelope;
        std::string idet;
        if (!exec::VerifyTeachingPreviewContextIntegrity(ctx, &idet) || ctx.world == nullptr || ctx.catalog == nullptr || ctx.assets == nullptr) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "preview_context_integrity_failed", det);
        const TeachingWorldRuntimeCheck wchk{true, ctx.pins.require_fixture, ctx.pins.require_clamp, ctx.now_monotonic_ns, ctx.max_world_age_ns, ctx.world->revision, ctx.world->calibration_revision, ctx.world->world_id, ctx.world->world_sha256, ctx.world->snapshot_sha256, ctx.world->scene_geometry_hash, ctx.pins.required_object_ids};
        if (VerifyTeachingWorldHandle(ctx.world, wchk) != TeachingWorldStatus::OK) return detail::FailHash(TeachingHashStatus::POLICY_VIOLATION, "world_runtime_check_failed", det);
        if (!IsValidTeachingSha256Hex64(prog.draft_sha256)) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "missing_or_invalid_program_draft_sha256", det);

        TeachingPreviewHashResult built{};
        if (const auto st = ComputeTeachingDraftSha256(prog, *ctx.world, *ctx.catalog, *ctx.assets, built.draft_sha256, nullptr, det); st != TeachingHashStatus::OK) return st;
        exec::RestrictedIrReport ir_rep{};
        if (exec::ValidateTeachingRestrictedIr(prog.burst_ir, ctx, &prog.source_map, ir_rep) != exec::RestrictedIrStatus::OK) return detail::FailHash(TeachingHashStatus::POLICY_VIOLATION, "restricted_ir_validation_failed", det);
        if (const auto st = BuildTeachingExecutionPins(ctx, prog.resolved_recipe_ids, built.pins, in.optional_calibration, in.policy_extras, det); st != TeachingHashStatus::OK) return st;
        if (built.pins.recipe_content_hash != prog.recipe_content_hash) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "program_recipe_pin_mismatch", det);
        if (has_exp_pins) if (const auto st = VerifyTeachingExecutionPinsMatch(exp_pins, built.pins, det); st != TeachingHashStatus::OK) return st;

        const auto& ev = pf.evidence;
        if (pf.status != exec::BurstPreflightStatus::OK || pf.failed_stage != exec::BurstPreflightStage::NONE || pf.world_status != TeachingWorldStatus::OK || pf.conflict_out_mask64 != 0ULL || ev.has_failed_sample || pf.samples.empty() || pf.samples.size() != env.nominal_samples || ev.total_samples_checked != static_cast<uint64_t>(pf.samples.size()) || env.nominal_bursts == 0u || env.nominal_bursts != ir_rep.motion_burst_count)
            return detail::FailHash(TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, "preflight_status_or_samples_not_pass", det);
        for (const auto& smp : pf.samples) if (smp.span.dialect != exec::SourceDialect::SKILL_FLOW_JSON || exec::LookupSemanticNodeForSpan(prog.source_map, smp.span).empty()) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "trajectory_sample_span_unmapped", det);
        if (env.base.status != TemplateGateStatus::OK || env.base.failed_stage != exec::BurstPreflightStage::NONE || !env.base.nominal_checked || env.base.corners_checked != 64u || env.base.failed_corner_index != -1 || !env.base.all_clear)
            return detail::FailHash(TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, "envelope_64_corner_invariant_failed", det);
        if (!ev.has_collision_report || ev.collision.verdict != CollisionVerdict::CLEAR || !ev.collision.colliding_id.empty() || ev.collision.link_index != -1 || !ev.has_clearance || !ev.clearance_complete || ev.clearance_scope != exec::DiagnosticClearanceScope::FULL_TRAJECTORY || !std::isfinite(ev.min_clearance_mm) || ev.min_clearance_mm < 0.0 || ev.min_clearance_mm >= kClearanceSentinelMm ||
            !std::isfinite(ev.collision.min_clearance_mm) || Cz(ev.collision.min_clearance_mm) != Cz(ev.min_clearance_mm) || !env.has_min_clearance || !std::isfinite(env.min_clearance_mm) || env.min_clearance_mm < 0.0 || env.min_clearance_mm >= kClearanceSentinelMm || !(env.min_clearance_mm <= ev.min_clearance_mm + 1.0e-9))
            return detail::FailHash(TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, "collision_clearance_invariant_failed", det);
        if (!ev.zones_configured || !ev.has_zone_report || ev.zone.verdict != robotcore::safety::ZoneVerdict::CLEAR) return detail::FailHash(TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, "workspace_zones_invariant_failed", det);
        if (!ev.has_shield_run || ev.shield_verdict != robotcore::safety::Verdict::ACCEPT || pf.shield_violation_code != 0u) return detail::FailHash(TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, "safety_shield_accept_invariant_failed", det);
        if (!ev.singularity_check_enabled || !detail::IsSingularityCheckConfigured(ctx.package.safety)) return detail::FailHash(TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, "singularity_check_unavailable", det);
        if (!ctx.is_t1_mode || !pf.is_t1_compatible || !ev.has_observed_tcp_speed || !std::isfinite(pf.max_tcp_speed_mm_s) || pf.max_tcp_speed_mm_s < 0.0 || pf.max_tcp_speed_mm_s > kIsoT1LimitMmS || !env.has_max_tcp_speed || !std::isfinite(env.max_tcp_speed_mm_s) || env.max_tcp_speed_mm_s < 0.0 || env.max_tcp_speed_mm_s > kIsoT1LimitMmS || !(env.max_tcp_speed_mm_s + 1.0e-9 >= pf.max_tcp_speed_mm_s))
            return detail::FailHash(TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, "t1_velocity_invariant_failed", det);
        std::vector<std::string> env_rids, prog_rids;
        if (CanonicalizeTeachingStringSet(env.verified_recipe_ids, env_rids) != TeachingHashStatus::OK || CanonicalizeTeachingStringSet(prog.resolved_recipe_ids, prog_rids) != TeachingHashStatus::OK || env_rids != prog_rids)
            return detail::FailHash(TeachingHashStatus::ACCEPTANCE_INVARIANT_FAILED, "verified_recipe_set_mismatch", det);
        const int nj = ctx.package.safety.num_joints;
        for (int j = 0; j < 11; ++j) {
            const double q = ctx.start_q11[static_cast<std::size_t>(j)];
            if (!std::isfinite(q) || (j >= nj && q != 0.0) || (j < nj && !(q >= ctx.package.safety.q_min[static_cast<std::size_t>(j)] && q <= ctx.package.safety.q_max[static_cast<std::size_t>(j)]))) return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "start_q11_out_of_limits", det);
        }
        if (in.optional_markers != nullptr) {
            const auto& ms = *in.optional_markers;
            if (ms.size() != ir_rep.simulation_markers.size()) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "simulation_marker_count_mismatch", det);
            for (std::size_t i = 0u; i < ms.size(); ++i) { const auto &a = ms[i], &b = ir_rep.simulation_markers[i]; if (a.block_index != b.block_index || a.kind != b.kind || a.recipe_id != b.recipe_id || a.native_node_id != b.native_node_id || a.semantic_node_id != b.semantic_node_id) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "simulation_marker_binding_mismatch", det); }
        }
        if (const auto st = ComputeTeachingTrajectoryDigest(pf.samples, in.optional_markers, built.trajectory_digest_sha256, det); st != TeachingHashStatus::OK) return st;
        // Zero self-hash (D2): "preview_hash" is strictly absent from the canonical preimage object.
        const nlohmann::json preimage{
            {"draft_sha256", built.draft_sha256}, {"native_skill_flow_sha256", prog.native_skill_flow_sha256},
            {"pins", {{"calibration_content_hash", built.pins.calibration_content_hash}, {"execution_backend", built.pins.execution_backend}, {"recipe_content_hash", built.pins.recipe_content_hash}, {"robot_package_hash", built.pins.robot_package_hash}, {"scene_geometry_hash", built.pins.scene_geometry_hash}, {"skill_catalog_hash", built.pins.skill_catalog_hash}, {"verification_policy_hash", built.pins.verification_policy_hash}}},
            {"policy_version", prog.policy_version}, {"schema", "teaching-preview-artifact-preimage/1.0"}, {"semantic_sha256", prog.semantic_flow.semantic_sha256}, {"source_map", SourceMapJson(prog.source_map)}, {"start_q11", CleanArr(ctx.start_q11)},
            {"trajectory", {{"digest_sha256", built.trajectory_digest_sha256}, {"marker_count", in.optional_markers != nullptr ? in.optional_markers->size() : 0u}, {"sample_count", pf.samples.size()}}},
            {"verification", {{"checks", {{"collision", "PASS"}, {"ik", "PASS"}, {"reachability", "PASS"}, {"shield", "PASS"}, {"singularity", "PASS"}, {"submit_io", "PASS"}, {"t1_velocity", "PASS"}, {"workspace_zones", "PASS"}}},
                              {"collision", {{"clearance_scope", "FULL_TRAJECTORY"}, {"min_clearance_mm", Cz(ev.min_clearance_mm)}, {"verdict", "CLEAR"}}},
                              {"envelope", {{"all_clear", true}, {"corners_checked", 64}, {"failed_corner_index", -1}, {"max_tcp_speed_mm_s", Cz(env.max_tcp_speed_mm_s)}, {"min_clearance_mm", Cz(env.min_clearance_mm)}, {"nominal_bursts", env.nominal_bursts}, {"nominal_checked", true}, {"nominal_samples", env.nominal_samples}}},
                              {"failed_stage", "NONE"}, {"result", "PASS"}, {"shield", {{"verdict", "ACCEPT"}, {"violation_code", 0}}}, {"t1_velocity", {{"limit_mm_s", kIsoT1LimitMmS}, {"max_observed_mm_s", Cz(pf.max_tcp_speed_mm_s)}}}, {"workspace_zones", "CLEAR"}}},
            {"world", {{"calibration_revision", ctx.world->calibration_revision}, {"clock_domain", ctx.world->clock_domain}, {"exact_scene_geometry_hash", ctx.world->scene_geometry_hash}, {"revision", ctx.world->revision}, {"snapshot_sha256", ctx.world->snapshot_sha256}, {"world_id", ctx.world->world_id}, {"world_kind", ctx.world->world_kind}, {"world_sha256", ctx.world->world_sha256}}}
        };
        if (preimage.contains("preview_hash")) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "self_hash_forbidden", det);
        std::string pre_str;
        if (const auto fst = detail::FinalizeCanonicalJsonString(DumpStrict(preimage), built.preview_hash, &pre_str, det); fst != TeachingHashStatus::OK) return fst;
        if (!exec::VerifyTeachingPreviewContextIntegrity(ctx, &idet)) return detail::FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "post_hash_context_integrity_failed", det);
        out_res = std::move(built); if (out_pre != nullptr) *out_pre = std::move(pre_str);
        return TeachingHashStatus::OK;
    } catch (...) { out_res = {}; if (out_pre != nullptr) out_pre->clear(); return detail::FailHash(TeachingHashStatus::INVALID_INPUT, "internal_preview_hash_exception", det); }
}
}  // namespace robotcontroller::planning
