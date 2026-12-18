// Non-RT immutable semantic-world/1.0 snapshot bundle, authoritative hashes & runtime verifier (AI-TEACH-01-CF01, R3).
// Never elevates legacy ValidatedSceneView into a verified teaching world; SafetyShield remains the hard-RT boundary.
#pragma once
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace robotcontroller::planning {

inline constexpr std::size_t kMaxTeachingWorldJsonBytes = 262144u;
inline constexpr const char* kTeachingSemanticWorldSchemaV10 = "semantic-world/1.0";
inline constexpr const char* kTeachingInnerSnapshotSchemaV01 = "world-snapshot/0.1";

enum class TeachingWorldStatus : uint8_t {
    OK = 0, WORLD_REQUIRED = 1, WORLD_EMPTY = 2, WORLD_STALE = 3, WORLD_REVISION_MISMATCH = 4,
    WORLD_PROVENANCE_INVALID = 5, WORLD_CLOCK_MISMATCH = 6, WORLD_GEOMETRY_MISMATCH = 7,
    WORLD_CALIBRATION_MISMATCH = 8, WORLD_REQUIRED_OBJECT_MISSING = 9,
    PARSE_ERROR = 10, SCHEMA_INVALID = 11, GEOMETRY_INVALID = 12, REFERENCE_INVALID = 13
};

const char* ToString(TeachingWorldStatus status) noexcept;

struct TeachingWorldFrame {
    std::string frame_id, parent_id;
    std::array<double, 16> transform_parent_to_frame{};
};

struct TeachingWorldObb {
    std::string obstacle_id, frame_id, kind;
    std::array<double, 3> center_mm{}, half_extents_mm{};
    std::array<double, 4> quat_wxyz{};
};

struct TeachingWorldObject {
    std::string object_id, frame_id, obstacle_id;
};

struct TeachingWorldSeam {
    std::string seam_id, workpiece_id, frame_id, path_ref, entry_pose_ref, exit_pose_ref;
    std::vector<std::string> approved_recipe_ids;
};

struct TeachingWorldSnapshot {
    std::string world_id, world_kind, clock_domain, producer;
    std::string provenance_source, provenance_source_id, provenance_model_sha256;
    double provenance_confidence = 0.0;
    bool has_provenance_confidence = false;
    uint64_t revision = 0, calibration_revision = 0, snapshot_ts_ns = 0, captured_ns = 0;
    std::string canonical_world_json, canonical_snapshot_json;
    std::string world_sha256, snapshot_sha256, scene_geometry_hash;
    std::vector<TeachingWorldFrame> frames;
    std::vector<TeachingWorldObb> obstacles;
    std::vector<TeachingWorldObject> workpieces, fixtures, clamps;
    std::vector<TeachingWorldSeam> seams;
    ValidatedSceneView collision_view{};
};

using TeachingWorldHandle = std::shared_ptr<const TeachingWorldSnapshot>;

struct TeachingWorldValidationPolicy {
    bool require_sim_phase1 = true, require_fixture = false, require_clamp = false;
    double min_scan_confidence = 0.50;
    std::vector<std::string> required_object_ids;
};

struct TeachingWorldRuntimeCheck {
    bool require_sim_phase1 = true, require_fixture = false, require_clamp = false;
    uint64_t now_monotonic_ns = 0, max_age_ns = 0;
    uint64_t expected_revision = 0, expected_calibration_revision = 0;
    std::string_view expected_world_id{}, expected_world_sha256{};
    std::string_view expected_snapshot_sha256{}, expected_scene_geometry_hash{};
    std::vector<std::string> required_object_ids;
};

TeachingWorldStatus BuildVerifiedTeachingWorldSnapshot(
    std::string_view raw_semantic_world_json, uint64_t captured_monotonic_ns,
    const TeachingWorldValidationPolicy& policy, TeachingWorldHandle& out_world,
    std::string* out_detail = nullptr) noexcept;

TeachingWorldStatus VerifyTeachingWorldHandle(
    const TeachingWorldHandle& world, const TeachingWorldRuntimeCheck& check) noexcept;

bool VerifyTeachingWorldDigestIntegrity(const TeachingWorldSnapshot& world) noexcept;
bool HasTeachingWorldObject(const TeachingWorldSnapshot& world, std::string_view object_id) noexcept;
const TeachingWorldSeam* FindTeachingWorldSeam(const TeachingWorldSnapshot& world, std::string_view seam_id) noexcept;

}  // namespace robotcontroller::planning
