// Immutable approved welding recipes, poses, paths, canonical hashes & exact world-asset resolution (AI-TEACH-01-CF03, R2).
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotcontroller::planning {
namespace detail { bool IsSafeTeachingCatalogId(std::string_view s) noexcept; }

namespace {

constexpr double kPi = 3.14159265358979323846, kMaxPoseCoordMm = 1.0e6, kMaxPoseRpyRad = 2.0 * kPi + 1.0e-6;
constexpr double kMaxUnboundedSpeedMmS = 5000.0, kMaxWireFeedMmMin = 50000.0, kEntryPathMatchTol = 1.0e-6, kMinPathStepTol = 1.0e-6;
constexpr uint64_t kMaxWeldTimeoutNs = 60000000000ULL;

inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
inline bool IsNegZero(double v) noexcept { return v == 0.0 && std::signbit(v); }
inline TeachingCatalogStatus SetFail(TeachingCatalogStatus st, const char* msg, std::string* out_detail) {
    if (out_detail != nullptr) { *out_detail = msg; }
    return st;
}
bool ValidateXyzRpy(const std::array<double, 6>& p, bool forbid_neg_zero) noexcept {
    for (std::size_t i = 0u; i < 6u; ++i) {
        if (!std::isfinite(p[i]) || (forbid_neg_zero && IsNegZero(p[i])) || std::fabs(p[i]) > ((i < 3u) ? kMaxPoseCoordMm : kMaxPoseRpyRad)) { return false; }
    }
    return true;
}
std::array<double, 6> NormalizeXyzRpy(const std::array<double, 6>& p) noexcept {
    return {CleanZero(p[0]), CleanZero(p[1]), CleanZero(p[2]), CleanZero(p[3]), CleanZero(p[4]), CleanZero(p[5])};
}
nlohmann::json XyzRpyToJson(const std::array<double, 6>& p) {
    return nlohmann::json::array({CleanZero(p[0]), CleanZero(p[1]), CleanZero(p[2]), CleanZero(p[3]), CleanZero(p[4]), CleanZero(p[5])});
}

TeachingCatalogStatus ValidateWeldRecipeFields(
    const welding::WeldRecipe& r, const robotcore::safety::SafetyConfig* optional_safety_cfg,
    bool forbid_neg_zero, const char*& out_detail) noexcept {
    if (!detail::IsSafeTeachingCatalogId(r.recipe_id)) { out_detail = "invalid_recipe_id"; return TeachingCatalogStatus::ASSET_INVALID; }
    const double vals[6] = {r.wire_feed_mm_min, r.voltage_v, r.current_a, r.travel_speed_mm_s, r.crater_wire_feed_mm_min, r.crater_voltage_v};
    for (double v : vals) {
        if (!std::isfinite(v) || (forbid_neg_zero && IsNegZero(v))) { out_detail = "non_finite_or_neg_zero_recipe_param"; return TeachingCatalogStatus::ASSET_INVALID; }
    }
    if (r.wire_feed_mm_min <= 0.0 || r.wire_feed_mm_min > kMaxWireFeedMmMin || r.travel_speed_mm_s <= 0.0 || r.travel_speed_mm_s > kMaxUnboundedSpeedMmS ||
        r.voltage_v < 5.0 || r.voltage_v > 60.0 || r.current_a < 10.0 || r.current_a > 600.0 ||
        r.crater_wire_feed_mm_min < 0.0 || r.crater_wire_feed_mm_min > kMaxWireFeedMmMin || r.crater_voltage_v < 0.0 || r.crater_voltage_v > 60.0 ||
        (r.crater_fill_ns > 0ULL && (r.crater_wire_feed_mm_min <= 0.0 || r.crater_voltage_v < 5.0)) ||
        r.ignition_timeout_ns == 0ULL || r.ignition_timeout_ns > kMaxWeldTimeoutNs || r.stale_feedback_ns == 0ULL || r.stale_feedback_ns > kMaxWeldTimeoutNs ||
        r.preflow_ns > kMaxWeldTimeoutNs || r.crater_fill_ns > kMaxWeldTimeoutNs || r.postflow_ns > kMaxWeldTimeoutNs || r.arc_loss_timeout_ns > kMaxWeldTimeoutNs) {
        out_detail = "recipe_parameters_out_of_bounds"; return TeachingCatalogStatus::ASSET_INVALID;
    }
    if (optional_safety_cfg != nullptr) {
        const auto ws = welding::ValidateWeldRecipe(r, *optional_safety_cfg);
        if (ws == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED) { out_detail = "recipe_exceeds_safety_config_limits"; return TeachingCatalogStatus::SAFETY_LIMIT_EXCEEDED; }
        if (ws != welding::WeldStatus::OK) { out_detail = "recipe_rejected_by_safety_config"; return TeachingCatalogStatus::ASSET_INVALID; }
    }
    return TeachingCatalogStatus::OK;
}

welding::WeldRecipe NormalizeRecipe(const welding::WeldRecipe& in) {
    welding::WeldRecipe r = in;
    r.wire_feed_mm_min = CleanZero(r.wire_feed_mm_min); r.voltage_v = CleanZero(r.voltage_v); r.current_a = CleanZero(r.current_a);
    r.travel_speed_mm_s = CleanZero(r.travel_speed_mm_s); r.crater_wire_feed_mm_min = CleanZero(r.crater_wire_feed_mm_min); r.crater_voltage_v = CleanZero(r.crater_voltage_v);
    return r;
}

nlohmann::json RecipeToCanonicalJsonObject(const welding::WeldRecipe& r) {
    return nlohmann::json{
        {"arc_loss_timeout_ns", r.arc_loss_timeout_ns}, {"crater_fill_ns", r.crater_fill_ns},
        {"crater_voltage_v", CleanZero(r.crater_voltage_v)}, {"crater_wire_feed_mm_min", CleanZero(r.crater_wire_feed_mm_min)},
        {"current_a", CleanZero(r.current_a)}, {"ignition_timeout_ns", r.ignition_timeout_ns},
        {"postflow_ns", r.postflow_ns}, {"preflow_ns", r.preflow_ns}, {"recipe_id", r.recipe_id},
        {"schema", "teaching-weld-recipe/1.0"}, {"stale_feedback_ns", r.stale_feedback_ns},
        {"travel_speed_mm_s", CleanZero(r.travel_speed_mm_s)}, {"voltage_v", CleanZero(r.voltage_v)}, {"wire_feed_mm_min", CleanZero(r.wire_feed_mm_min)}
    };
}

TeachingCatalogStatus ValidatePoseFields(
    const TeachingApprovedPose& p, const robotcore::safety::SafetyConfig* optional_safety_cfg,
    bool forbid_neg_zero, const char*& out_detail) noexcept {
    if (!detail::IsSafeTeachingCatalogId(p.pose_id) || !detail::IsSafeTeachingCatalogId(p.frame_id)) { out_detail = "invalid_pose_or_frame_id"; return TeachingCatalogStatus::ASSET_INVALID; }
    if (!ValidateXyzRpy(p.xyz_rpy_mm_rad, forbid_neg_zero)) { out_detail = "invalid_pose_coordinates"; return TeachingCatalogStatus::ASSET_INVALID; }
    if (!std::isfinite(p.approach_speed_mm_s) || (forbid_neg_zero && IsNegZero(p.approach_speed_mm_s)) ||
        p.approach_speed_mm_s <= 0.0 || p.approach_speed_mm_s > kMaxUnboundedSpeedMmS) { out_detail = "invalid_pose_approach_speed"; return TeachingCatalogStatus::ASSET_INVALID; }
    if (optional_safety_cfg != nullptr) {
        if (!optional_safety_cfg->check_process || !std::isfinite(optional_safety_cfg->travel_speed_max_mm_s) || optional_safety_cfg->travel_speed_max_mm_s <= 0.0) {
            out_detail = "safety_config_process_limits_invalid"; return TeachingCatalogStatus::ASSET_INVALID;
        }
        if (p.approach_speed_mm_s > optional_safety_cfg->travel_speed_max_mm_s) { out_detail = "pose_approach_speed_exceeds_safety_limit"; return TeachingCatalogStatus::SAFETY_LIMIT_EXCEEDED; }
    }
    return TeachingCatalogStatus::OK;
}

TeachingCatalogStatus ValidatePathFields(const TeachingApprovedPath& path, bool forbid_neg_zero, const char*& out_detail) noexcept {
    if (!detail::IsSafeTeachingCatalogId(path.path_id) || !detail::IsSafeTeachingCatalogId(path.frame_id)) { out_detail = "invalid_path_or_frame_id"; return TeachingCatalogStatus::ASSET_INVALID; }
    if (path.waypoints_xyz_rpy_mm_rad.size() < 2u || path.waypoints_xyz_rpy_mm_rad.size() > kMaxApprovedPathWaypoints) { out_detail = "invalid_path_waypoint_count"; return TeachingCatalogStatus::ASSET_INVALID; }
    for (std::size_t i = 0u; i < path.waypoints_xyz_rpy_mm_rad.size(); ++i) {
        if (!ValidateXyzRpy(path.waypoints_xyz_rpy_mm_rad[i], forbid_neg_zero)) { out_detail = "invalid_path_waypoint_coordinates"; return TeachingCatalogStatus::ASSET_INVALID; }
        if (i > 0u) {
            double max_delta = 0.0;
            for (std::size_t axis = 0u; axis < 6u; ++axis) { max_delta = std::max(max_delta, std::fabs(path.waypoints_xyz_rpy_mm_rad[i][axis] - path.waypoints_xyz_rpy_mm_rad[i - 1u][axis])); }
            if (!std::isfinite(max_delta) || max_delta <= kMinPathStepTol) { out_detail = "degenerate_consecutive_path_waypoints"; return TeachingCatalogStatus::ASSET_INVALID; }
        }
    }
    return TeachingCatalogStatus::OK;
}

std::string ComputeRecipeSetHashFromSortedEntries(const std::vector<const TeachingApprovedRecipeEntry*>& sorted_entries) {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto* entry : sorted_entries) { arr.push_back(RecipeToCanonicalJsonObject(entry->recipe)); }
    const std::string dump = nlohmann::json{{"recipes", std::move(arr)}, {"schema", "teaching-recipe-set/1.0"}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
    return ComputeSha256Hex(dump.data(), dump.size());
}

std::string ComputeAssetsContentHash(const TeachingApprovedAssets& assets) {
    nlohmann::json poses_j = nlohmann::json::array(), paths_j = nlohmann::json::array();
    for (const auto& p : assets.poses) {
        poses_j.push_back(nlohmann::json{{"approach_speed_mm_s", CleanZero(p.approach_speed_mm_s)}, {"frame_id", p.frame_id},
                                         {"pose_id", p.pose_id}, {"xyz_rpy_mm_rad", XyzRpyToJson(p.xyz_rpy_mm_rad)}});
    }
    for (const auto& pt : assets.paths) {
        nlohmann::json wps = nlohmann::json::array();
        for (const auto& w : pt.waypoints_xyz_rpy_mm_rad) { wps.push_back(XyzRpyToJson(w)); }
        paths_j.push_back(nlohmann::json{{"frame_id", pt.frame_id}, {"path_id", pt.path_id}, {"waypoints_xyz_rpy_mm_rad", std::move(wps)}});
    }
    const std::string dump = nlohmann::json{{"paths", std::move(paths_j)}, {"poses", std::move(poses_j)},
                                            {"recipe_content_hash", assets.recipe_content_hash}, {"schema", "teaching-approved-assets/1.0"}}
                                 .dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
    return ComputeSha256Hex(dump.data(), dump.size());
}

bool WorldHasFrame(const TeachingWorldSnapshot& world, std::string_view frame_id) noexcept {
    if (frame_id == "base") { return true; }
    for (const auto& fr : world.frames) { if (fr.frame_id == frame_id) { return true; } }
    return false;
}
bool XyzRpyWithinTol(const std::array<double, 6>& a, const std::array<double, 6>& b, double tol) noexcept {
    for (std::size_t i = 0u; i < 6u; ++i) { const double d = std::fabs(a[i] - b[i]); if (!std::isfinite(d) || d > tol) { return false; } }
    return true;
}
void ClearRecipeEntry(TeachingApprovedRecipeEntry& out) noexcept {
    out.recipe.recipe_id.clear(); out.canonical_json.clear(); out.content_sha256.clear();
    out.recipe.wire_feed_mm_min = 0.0; out.recipe.voltage_v = 0.0; out.recipe.current_a = 0.0;
    out.recipe.travel_speed_mm_s = 0.0; out.recipe.crater_wire_feed_mm_min = 0.0; out.recipe.crater_voltage_v = 0.0;
    out.recipe.preflow_ns = 0ULL; out.recipe.ignition_timeout_ns = 0ULL; out.recipe.crater_fill_ns = 0ULL;
    out.recipe.postflow_ns = 0ULL; out.recipe.arc_loss_timeout_ns = 0ULL; out.recipe.stale_feedback_ns = 0ULL;
}
template <typename Vec, typename KeyFn>
bool SortAndCheckUnique(Vec& vec, KeyFn key_fn) {
    std::sort(vec.begin(), vec.end(), [&](const auto& a, const auto& b) { return key_fn(a) < key_fn(b); });
    for (std::size_t i = 1u; i < vec.size(); ++i) { if (key_fn(vec[i - 1u]) == key_fn(vec[i])) { return false; } }
    return true;
}

}  // namespace

TeachingCatalogStatus ComputeCanonicalWeldRecipeHash(
    const welding::WeldRecipe& recipe, std::string& out_sha256,
    std::string* out_canonical_json, const robotcore::safety::SafetyConfig* optional_safety_cfg) noexcept {
    try {
        out_sha256.clear(); if (out_canonical_json != nullptr) { out_canonical_json->clear(); }
        const char* det = nullptr;
        if (const auto vst = ValidateWeldRecipeFields(recipe, optional_safety_cfg, false, det); vst != TeachingCatalogStatus::OK) { return vst; }
        std::string canonical = RecipeToCanonicalJsonObject(NormalizeRecipe(recipe)).dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        std::string sha = ComputeSha256Hex(canonical.data(), canonical.size());
        if (!IsValidSha256Hex64(sha)) { return TeachingCatalogStatus::ASSET_INVALID; }
        out_sha256 = std::move(sha);
        if (out_canonical_json != nullptr) { *out_canonical_json = std::move(canonical); }
        return TeachingCatalogStatus::OK;
    } catch (...) {
        out_sha256.clear(); if (out_canonical_json != nullptr) { out_canonical_json->clear(); }
        return TeachingCatalogStatus::ASSET_INVALID;
    }
}

TeachingCatalogStatus BuildVerifiedTeachingApprovedAssets(
    const TeachingApprovedAssetsInput& input, TeachingApprovedAssetsHandle& out_assets,
    const robotcore::safety::SafetyConfig* optional_safety_cfg, std::string* out_detail) noexcept {
    try {
        out_assets.reset(); if (out_detail != nullptr) { out_detail->clear(); }
        if (input.recipes.empty() || input.recipes.size() > kMaxApprovedRecipes || input.poses.empty() || input.poses.size() > kMaxApprovedPoses ||
            input.paths.empty() || input.paths.size() > kMaxApprovedPaths) {
            return SetFail(TeachingCatalogStatus::ASSET_INVALID, "approved_assets_cardinality_invalid", out_detail);
        }
        TeachingApprovedAssets built{};
        built.recipes.reserve(input.recipes.size());
        for (const auto& r : input.recipes) {
            const char* det = nullptr;
            if (const auto vst = ValidateWeldRecipeFields(r, optional_safety_cfg, false, det); vst != TeachingCatalogStatus::OK) { return SetFail(vst, det, out_detail); }
            TeachingApprovedRecipeEntry e{NormalizeRecipe(r), {}, {}};
            e.canonical_json = RecipeToCanonicalJsonObject(e.recipe).dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
            e.content_sha256 = ComputeSha256Hex(e.canonical_json.data(), e.canonical_json.size());
            if (!IsValidSha256Hex64(e.content_sha256)) { return SetFail(TeachingCatalogStatus::ASSET_INVALID, "recipe_digest_failed", out_detail); }
            built.recipes.push_back(std::move(e));
        }
        if (!SortAndCheckUnique(built.recipes, [](const auto& x) -> const std::string& { return x.recipe.recipe_id; })) {
            return SetFail(TeachingCatalogStatus::DUPLICATE_BINDING, "duplicate_approved_recipe_id", out_detail);
        }
        built.poses.reserve(input.poses.size());
        for (const auto& p : input.poses) {
            const char* det = nullptr;
            if (const auto vst = ValidatePoseFields(p, optional_safety_cfg, false, det); vst != TeachingCatalogStatus::OK) { return SetFail(vst, det, out_detail); }
            built.poses.push_back(TeachingApprovedPose{p.pose_id, p.frame_id, NormalizeXyzRpy(p.xyz_rpy_mm_rad), CleanZero(p.approach_speed_mm_s)});
        }
        if (!SortAndCheckUnique(built.poses, [](const auto& x) -> const std::string& { return x.pose_id; })) {
            return SetFail(TeachingCatalogStatus::DUPLICATE_BINDING, "duplicate_approved_pose_id", out_detail);
        }
        built.paths.reserve(input.paths.size());
        for (const auto& pt : input.paths) {
            const char* det = nullptr;
            if (const auto vst = ValidatePathFields(pt, false, det); vst != TeachingCatalogStatus::OK) { return SetFail(vst, det, out_detail); }
            TeachingApprovedPath norm{pt.path_id, pt.frame_id, {}}; norm.waypoints_xyz_rpy_mm_rad.reserve(pt.waypoints_xyz_rpy_mm_rad.size());
            for (const auto& w : pt.waypoints_xyz_rpy_mm_rad) { norm.waypoints_xyz_rpy_mm_rad.push_back(NormalizeXyzRpy(w)); }
            built.paths.push_back(std::move(norm));
        }
        if (!SortAndCheckUnique(built.paths, [](const auto& x) -> const std::string& { return x.path_id; })) {
            return SetFail(TeachingCatalogStatus::DUPLICATE_BINDING, "duplicate_approved_path_id", out_detail);
        }
        std::vector<const TeachingApprovedRecipeEntry*> rptrs; rptrs.reserve(built.recipes.size());
        for (const auto& r : built.recipes) { rptrs.push_back(&r); }
        built.recipe_content_hash = ComputeRecipeSetHashFromSortedEntries(rptrs);
        built.assets_content_hash = ComputeAssetsContentHash(built);
        if (!IsValidSha256Hex64(built.recipe_content_hash) || !IsValidSha256Hex64(built.assets_content_hash)) {
            return SetFail(TeachingCatalogStatus::ASSET_INVALID, "assets_digest_failed", out_detail);
        }
        out_assets = std::make_shared<const TeachingApprovedAssets>(std::move(built));
        return TeachingCatalogStatus::OK;
    } catch (...) {
        out_assets.reset();
        if (out_detail != nullptr) { try { *out_detail = "internal_assets_builder_exception"; } catch (...) { out_detail->clear(); } }
        return TeachingCatalogStatus::ASSET_INVALID;
    }
}

bool VerifyTeachingApprovedAssetsIntegrity(const TeachingApprovedAssets& assets) noexcept {
    try {
        if (assets.recipes.empty() || assets.recipes.size() > kMaxApprovedRecipes || assets.poses.empty() || assets.poses.size() > kMaxApprovedPoses ||
            assets.paths.empty() || assets.paths.size() > kMaxApprovedPaths || !IsValidSha256Hex64(assets.recipe_content_hash) || !IsValidSha256Hex64(assets.assets_content_hash)) { return false; }
        std::vector<const TeachingApprovedRecipeEntry*> rptrs; rptrs.reserve(assets.recipes.size());
        for (std::size_t i = 0u; i < assets.recipes.size(); ++i) {
            const auto& e = assets.recipes[i]; const char* det = nullptr;
            if ((i > 0u && !(assets.recipes[i - 1u].recipe.recipe_id < e.recipe.recipe_id)) || ValidateWeldRecipeFields(e.recipe, nullptr, true, det) != TeachingCatalogStatus::OK) { return false; }
            const std::string canon = RecipeToCanonicalJsonObject(e.recipe).dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
            if (e.canonical_json != canon || !IsValidSha256Hex64(e.content_sha256) || ComputeSha256Hex(canon.data(), canon.size()) != e.content_sha256) { return false; }
            rptrs.push_back(&e);
        }
        for (std::size_t i = 0u; i < assets.poses.size(); ++i) {
            const char* det = nullptr;
            if ((i > 0u && !(assets.poses[i - 1u].pose_id < assets.poses[i].pose_id)) || ValidatePoseFields(assets.poses[i], nullptr, true, det) != TeachingCatalogStatus::OK) { return false; }
        }
        for (std::size_t i = 0u; i < assets.paths.size(); ++i) {
            const char* det = nullptr;
            if ((i > 0u && !(assets.paths[i - 1u].path_id < assets.paths[i].path_id)) || ValidatePathFields(assets.paths[i], true, det) != TeachingCatalogStatus::OK) { return false; }
        }
        return ComputeRecipeSetHashFromSortedEntries(rptrs) == assets.recipe_content_hash && ComputeAssetsContentHash(assets) == assets.assets_content_hash;
    } catch (...) { return false; }
}

const TeachingApprovedRecipeEntry* FindApprovedRecipe(const TeachingApprovedAssets& a, std::string_view id) noexcept {
    if (id.empty()) return nullptr;
    for (const auto& e : a.recipes) if (e.recipe.recipe_id == id) return &e;
    return nullptr;
}
const TeachingApprovedPose* FindApprovedPose(const TeachingApprovedAssets& a, std::string_view id) noexcept {
    if (id.empty()) return nullptr;
    for (const auto& p : a.poses) if (p.pose_id == id) return &p;
    return nullptr;
}
const TeachingApprovedPath* FindApprovedPath(const TeachingApprovedAssets& a, std::string_view id) noexcept {
    if (id.empty()) return nullptr;
    for (const auto& p : a.paths) if (p.path_id == id) return &p;
    return nullptr;
}

TeachingCatalogStatus ComputeResolvedRecipeSetHash(
    const TeachingApprovedAssets& assets, const std::vector<std::string>& recipe_ids,
    std::string& out_sha256, std::string* out_detail) noexcept {
    try {
        out_sha256.clear(); if (out_detail != nullptr) out_detail->clear();
        if (!VerifyTeachingApprovedAssetsIntegrity(assets)) return SetFail(TeachingCatalogStatus::ASSET_INVALID, "assets_integrity_invalid", out_detail);
        if (recipe_ids.empty() || recipe_ids.size() > kMaxApprovedRecipes) return SetFail(TeachingCatalogStatus::ASSET_INVALID, "invalid_recipe_id_set_size", out_detail);
        std::vector<const TeachingApprovedRecipeEntry*> resolved; resolved.reserve(recipe_ids.size());
        for (const auto& rid : recipe_ids) {
            const auto* entry = FindApprovedRecipe(assets, rid);
            if (entry == nullptr) return SetFail(TeachingCatalogStatus::NOT_FOUND, "resolved_recipe_not_approved", out_detail);
            resolved.push_back(entry);
        }
        std::sort(resolved.begin(), resolved.end(), [](const auto* a, const auto* b) { return a->recipe.recipe_id < b->recipe.recipe_id; });
        resolved.erase(std::unique(resolved.begin(), resolved.end()), resolved.end());
        std::string sha = ComputeRecipeSetHashFromSortedEntries(resolved);
        if (!IsValidSha256Hex64(sha)) return SetFail(TeachingCatalogStatus::ASSET_INVALID, "recipe_set_digest_failed", out_detail);
        out_sha256 = std::move(sha); return TeachingCatalogStatus::OK;
    } catch (...) {
        out_sha256.clear();
        if (out_detail != nullptr) { try { *out_detail = "internal_recipe_set_hash_exception"; } catch (...) { out_detail->clear(); } }
        return TeachingCatalogStatus::ASSET_INVALID;
    }
}

TeachingCatalogStatus VerifyWorldAssetBindings(const TeachingWorldSnapshot& world, const TeachingApprovedAssets& assets, std::string* out_detail) noexcept {
    try {
        if (out_detail != nullptr) out_detail->clear();
        if (!VerifyTeachingWorldDigestIntegrity(world)) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, "world_integrity_invalid", out_detail);
        if (!VerifyTeachingApprovedAssetsIntegrity(assets)) return SetFail(TeachingCatalogStatus::ASSET_INVALID, "assets_integrity_invalid", out_detail);
        if (world.seams.empty()) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, "world_has_no_seams", out_detail);
        std::vector<std::string_view> seen_seams; seen_seams.reserve(world.seams.size());
        for (const auto& seam : world.seams) {
            if (std::find(seen_seams.begin(), seen_seams.end(), std::string_view(seam.seam_id)) != seen_seams.end())
                return SetFail(TeachingCatalogStatus::DUPLICATE_BINDING, "duplicate_world_seam_id", out_detail);
            seen_seams.push_back(seam.seam_id);
            if (!WorldHasFrame(world, seam.frame_id)) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, "seam_unknown_world_frame", out_detail);
            const auto* path = FindApprovedPath(assets, seam.path_ref);
            if (path == nullptr || path->frame_id != seam.frame_id) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, path == nullptr ? "missing_approved_path" : "path_frame_mismatch", out_detail);
            const auto* entry = FindApprovedPose(assets, seam.entry_pose_ref);
            if (entry == nullptr || entry->frame_id != seam.frame_id) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, entry == nullptr ? "missing_approved_entry_pose" : "entry_pose_frame_mismatch", out_detail);
            if (!XyzRpyWithinTol(entry->xyz_rpy_mm_rad, path->waypoints_xyz_rpy_mm_rad.front(), kEntryPathMatchTol))
                return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, "entry_pose_path_start_mismatch", out_detail);
            const auto* exit_pose = FindApprovedPose(assets, seam.exit_pose_ref);
            if (exit_pose == nullptr || exit_pose->frame_id != seam.frame_id) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, exit_pose == nullptr ? "missing_approved_exit_pose" : "exit_pose_frame_mismatch", out_detail);
            if (seam.approved_recipe_ids.empty()) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, "seam_has_no_approved_recipes", out_detail);
            for (std::size_t i = 0u; i < seam.approved_recipe_ids.size(); ++i) {
                for (std::size_t j = 0u; j < i; ++j)
                    if (seam.approved_recipe_ids[j] == seam.approved_recipe_ids[i]) return SetFail(TeachingCatalogStatus::DUPLICATE_BINDING, "duplicate_seam_recipe_binding", out_detail);
                if (FindApprovedRecipe(assets, seam.approved_recipe_ids[i]) == nullptr) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, "missing_approved_recipe_for_seam", out_detail);
            }
        }
        return TeachingCatalogStatus::OK;
    } catch (...) {
        if (out_detail != nullptr) { try { *out_detail = "internal_world_binding_exception"; } catch (...) { out_detail->clear(); } }
        return TeachingCatalogStatus::REFERENCE_INVALID;
    }
}

TeachingCatalogStatus ResolveSeamExactRecipe(
    const TeachingWorldSnapshot& world, const TeachingApprovedAssets& assets, std::string_view seam_id,
    std::string_view recipe_id, TeachingApprovedRecipeEntry& out_entry, std::string* out_detail) noexcept {
    try {
        ClearRecipeEntry(out_entry); if (out_detail != nullptr) out_detail->clear();
        if (seam_id.empty() || recipe_id.empty()) return SetFail(TeachingCatalogStatus::NOT_FOUND, "empty_seam_or_recipe_id", out_detail);
        if (!VerifyTeachingWorldDigestIntegrity(world)) return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, "world_integrity_invalid", out_detail);
        if (!VerifyTeachingApprovedAssetsIntegrity(assets)) return SetFail(TeachingCatalogStatus::ASSET_INVALID, "assets_integrity_invalid", out_detail);
        const TeachingWorldSeam* seam = FindTeachingWorldSeam(world, seam_id);
        if (seam == nullptr) return SetFail(TeachingCatalogStatus::NOT_FOUND, "seam_not_found", out_detail);
        if (std::find(seam->approved_recipe_ids.begin(), seam->approved_recipe_ids.end(), recipe_id) == seam->approved_recipe_ids.end())
            return SetFail(TeachingCatalogStatus::REFERENCE_INVALID, "recipe_not_approved_for_seam", out_detail);
        const auto* entry = FindApprovedRecipe(assets, recipe_id);
        if (entry == nullptr) return SetFail(TeachingCatalogStatus::NOT_FOUND, "approved_recipe_not_found", out_detail);
        out_entry = *entry; return TeachingCatalogStatus::OK;
    } catch (...) {
        ClearRecipeEntry(out_entry);
        if (out_detail != nullptr) { try { *out_detail = "internal_recipe_resolve_exception"; } catch (...) { out_detail->clear(); } }
        return TeachingCatalogStatus::ASSET_INVALID;
    }
}

}  // namespace robotcontroller::planning
