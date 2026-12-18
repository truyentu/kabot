// Anti-corruption CypWeld weld-job/0.1 importer & SE(3) rigid transform verifier (M-ADAPT / F062, E4-U4).
// Enforces explicit units/frames/orientation format and never trusts upstream ik_checked flags.
#pragma once
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotcontroller::adapters {

enum class WeldJobImportStatus : uint8_t {
    OK = 0, IO_ERROR = 1, PARSE_ERROR = 2, UNSUPPORTED_VERSION = 3, INVALID_PROVENANCE = 4,
    MISSING_OR_INVALID_UNITS = 5, UNSUPPORTED_FRAME = 6, INVALID_TRANSFORM = 7, SEAM_NOT_ACCEPTED = 8,
    INVALID_TORCH_PATH = 9, INVALID_ORIENTATION = 10, UNSUPPORTED_EXTERNAL_AXES = 11,
    SAFETY_LIMIT_EXCEEDED = 12, ROBOT_OR_TOOL_MISMATCH = 13, CONFLICTING_WEAVE_OWNERSHIP = 14
};

enum class WeaveOwnership : uint8_t {
    UNSPECIFIED = 0, NONE = 1, UPSTREAM_PREEXPANDED = 2, CONTROLLER_PARAMETRIC = 3
};

const char* ToString(WeldJobImportStatus s) noexcept;
const char* ToString(WeaveOwnership ownership) noexcept;

struct WeldProvenanceInfo {
    std::string project_id, scan_asset_id, producer, producer_version, content_hash, workpiece_frame_id;
    uint64_t scan_revision = 0;
    std::size_t accepted_seam_count = 0;
    bool upstream_geometry_checked = false, upstream_ik_checked = false, upstream_collision_checked = false;
    WeaveOwnership weave_ownership = WeaveOwnership::UNSPECIFIED;
    bool trajectory_contains_weave = false;
};

struct ConvertedWeldJob {
    jobs::WaypointJob waypoint_job{};
    // Size == waypoints.size() - 1: index k is waypoints[k]->waypoints[k+1] (JobManager current_segment == k + 1; 0 is weld-off).
    std::vector<bool> segment_weld_active;
    WeldProvenanceInfo provenance{};
    std::string diagnostic;
};

bool VerifyRigidTransformAndInverse(const std::array<double, 16>& t_row_major,
                                    std::array<double, 16>& out_t_inv,
                                    double& out_max_identity_err) noexcept;

WeldJobImportStatus ImportCypWeldJobJson(const std::string& json_utf8,
                                         const std::string& target_robot_name,
                                         const std::string& expected_tcp_id,
                                         const robotcore::safety::SafetyConfig& safety_cfg,
                                         const welding::WeaveConfig& weave,
                                         bool is_t1_dry_run,
                                         ConvertedWeldJob& out_job);

WeldJobImportStatus ImportCypWeldJobFile(const std::filesystem::path& json_path,
                                         const std::string& target_robot_name,
                                         const std::string& expected_tcp_id,
                                         const robotcore::safety::SafetyConfig& safety_cfg,
                                         const welding::WeaveConfig& weave,
                                         bool is_t1_dry_run,
                                         ConvertedWeldJob& out_job);

}  // namespace robotcontroller::adapters
