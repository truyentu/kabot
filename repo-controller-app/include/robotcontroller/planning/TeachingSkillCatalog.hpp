// Non-RT immutable skill-catalog/1.0 verifier, exact approved welding recipe & pose/path assets (AI-TEACH-01-CF03, R2).
// Controller-owned 3-skill MVP catalog (v1.0) & exact asset resolution with zero default/active/slot fallback.
#pragma once
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include "robotcontroller/welding/WeldProcessTypes.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace robotcontroller::planning {

inline constexpr const char* kTeachingSkillCatalogSchemaV10 = "skill-catalog/1.0";
inline constexpr const char* kTeachingSkillVersionV10 = "1.0";
inline constexpr std::size_t kMaxTeachingSkillCatalogJsonBytes = 65536u;
inline constexpr std::size_t kTeachingMvpSkillCount = 3u;
inline constexpr uint32_t kMaxTeachingSkillTimeoutMs = 60000u;
inline constexpr std::size_t kMaxApprovedRecipes = 128u, kMaxApprovedPoses = 128u;
inline constexpr std::size_t kMaxApprovedPaths = 128u, kMaxApprovedPathWaypoints = 256u;

enum class TeachingCatalogStatus : uint8_t {
    OK = 0, PARSE_ERROR = 1, SCHEMA_INVALID = 2, POLICY_INVALID = 3,
    DUPLICATE_BINDING = 4, ASSET_INVALID = 5, SAFETY_LIMIT_EXCEEDED = 6,
    NOT_FOUND = 7, REFERENCE_INVALID = 8
};
const char* ToString(TeachingCatalogStatus status) noexcept;

struct TeachingSkillSpec {
    std::string skill_id, version, input_schema, output_schema, recovery_policy;
    std::vector<std::string> required_capabilities, resource_footprint, preconditions, expected_effects;
    bool preview_required = false; uint32_t timeout_ms = 0u;
};
struct TeachingSkillCatalog {
    std::string schema_version, catalog_id, canonical_json, catalog_sha256;
    uint64_t revision = 0ULL; std::vector<TeachingSkillSpec> skills;
};
using TeachingSkillCatalogHandle = std::shared_ptr<const TeachingSkillCatalog>;
struct TeachingApprovedPose {
    std::string pose_id, frame_id; std::array<double, 6> xyz_rpy_mm_rad{}; double approach_speed_mm_s = 0.0;
};
struct TeachingApprovedPath {
    std::string path_id, frame_id; std::vector<std::array<double, 6>> waypoints_xyz_rpy_mm_rad;
};
struct TeachingApprovedRecipeEntry { welding::WeldRecipe recipe{}; std::string canonical_json, content_sha256; };
struct TeachingApprovedAssetsInput {
    std::vector<welding::WeldRecipe> recipes; std::vector<TeachingApprovedPose> poses; std::vector<TeachingApprovedPath> paths;
};
struct TeachingApprovedAssets {
    std::vector<TeachingApprovedRecipeEntry> recipes; std::vector<TeachingApprovedPose> poses;
    std::vector<TeachingApprovedPath> paths; std::string recipe_content_hash, assets_content_hash;
};
using TeachingApprovedAssetsHandle = std::shared_ptr<const TeachingApprovedAssets>;

TeachingCatalogStatus BuildDefaultWeldingMvpCatalog(
    TeachingSkillCatalogHandle& out_catalog, std::string* out_detail = nullptr) noexcept;
TeachingCatalogStatus BuildVerifiedTeachingSkillCatalog(
    std::string_view raw_catalog_json, TeachingSkillCatalogHandle& out_catalog, std::string* out_detail = nullptr) noexcept;
bool VerifyTeachingSkillCatalogIntegrity(const TeachingSkillCatalog& catalog) noexcept;
const TeachingSkillSpec* FindTeachingSkill(const TeachingSkillCatalog& catalog, std::string_view skill_id) noexcept;

TeachingCatalogStatus ComputeCanonicalWeldRecipeHash(
    const welding::WeldRecipe& recipe, std::string& out_sha256, std::string* out_canonical_json = nullptr,
    const robotcore::safety::SafetyConfig* optional_safety_cfg = nullptr) noexcept;
TeachingCatalogStatus BuildVerifiedTeachingApprovedAssets(
    const TeachingApprovedAssetsInput& input, TeachingApprovedAssetsHandle& out_assets,
    const robotcore::safety::SafetyConfig* optional_safety_cfg = nullptr, std::string* out_detail = nullptr) noexcept;
bool VerifyTeachingApprovedAssetsIntegrity(const TeachingApprovedAssets& assets) noexcept;
const TeachingApprovedRecipeEntry* FindApprovedRecipe(const TeachingApprovedAssets& assets, std::string_view recipe_id) noexcept;
const TeachingApprovedPose* FindApprovedPose(const TeachingApprovedAssets& assets, std::string_view pose_id) noexcept;
const TeachingApprovedPath* FindApprovedPath(const TeachingApprovedAssets& assets, std::string_view path_id) noexcept;
TeachingCatalogStatus ComputeResolvedRecipeSetHash(
    const TeachingApprovedAssets& assets, const std::vector<std::string>& recipe_ids,
    std::string& out_sha256, std::string* out_detail = nullptr) noexcept;
TeachingCatalogStatus VerifyWorldAssetBindings(
    const TeachingWorldSnapshot& world, const TeachingApprovedAssets& assets, std::string* out_detail = nullptr) noexcept;
TeachingCatalogStatus ResolveSeamExactRecipe(
    const TeachingWorldSnapshot& world, const TeachingApprovedAssets& assets, std::string_view seam_id,
    std::string_view recipe_id, TeachingApprovedRecipeEntry& out_entry, std::string* out_detail = nullptr) noexcept;

}  // namespace robotcontroller::planning
