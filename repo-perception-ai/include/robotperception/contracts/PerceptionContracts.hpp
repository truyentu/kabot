// Versioned Non-RT C07 perception & world-snapshot contracts (M-WORLD / M-PER; ADR-003).
// Zero dependency on kernel implementation or servo hardware authority.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace robotperception::contracts {

inline constexpr const char* kWorldSnapshotSchema = "world-snapshot/0.1";
inline constexpr const char* kSeamProposalSchema = "seam-proposal/0.1";
inline constexpr const char* kPerceptionIpcSchema = "perception-ipc/0.1";
inline constexpr const char* kAiPredictionSchema = "ai-d9/0.1";
inline constexpr const char* kModelRegistrySchema = "model-registry/0.1";

enum class PerceptionStatus : uint8_t {
    OK = 0,
    INVALID_ARGUMENT = 1,
    PARSE_ERROR = 2,
    UNSUPPORTED_VERSION = 3,
    MISSING_OR_INVALID_UNITS = 4,
    INVALID_FRAME_GRAPH = 5,
    INVALID_TRANSFORM = 6,
    INVALID_OBB = 7,
    STALE_SNAPSHOT = 8,
    INSUFFICIENT_INLIERS = 9,
    OUTLIER_DOMINATED = 10,
    IO_ERROR = 11
};

const char* ToString(PerceptionStatus status) noexcept;
bool IsSafePerceptionId(const std::string& s) noexcept;
bool IsValidUtf8NoNul(const std::string& s) noexcept;

struct FrameEdge {
    std::string frame_id;
    std::string parent_id = "base";
    // Row-major 4x4 homogeneous SE(3) matrix T_{parent <- frame} with translation in mm.
    std::array<double, 16> transform_parent_to_frame{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0};
};

struct OrientedBoxObstacle {
    std::string obstacle_id;
    std::string frame_id = "base";
    std::string kind = "fixture";  // "table" | "fixture" | "workpiece" | "keepout"
    std::array<double, 3> center_mm{0.0, 0.0, 0.0};
    std::array<double, 3> half_extents_mm{10.0, 10.0, 10.0};
    std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0};
};

struct SeamProposal {
    std::string proposal_id;
    std::string project_id = "scan_proj";
    std::string scan_asset_id = "scan_asset";
    std::string workpiece_frame_id = "workpiece";
    std::string seam_id = "seam_01";
    std::string weld_side = "center";
    std::string review_status = "proposal";  // Invariant: M-PER NEVER emits "accepted"
    std::string model_id = "ransac_fillet_v1";
    std::string model_version = "0.1.0";
    std::string model_sha256{};
    std::string rollout_lane = "active";
    uint64_t ts_ns = 0;
    uint64_t scene_revision = 0;
    uint64_t scan_revision = 1;
    double confidence = 0.0;
    double rms_residual_mm = 0.0;
    double inference_ms = 0.0;
    std::array<double, 16> T_base_workpiece{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0};
    std::vector<std::array<double, 3>> seam_points_wp_mm;
    std::array<double, 3> surface_normal_wp{0.0, 0.0, 1.0};
    std::array<double, 3> seam_tangent_wp{1.0, 0.0, 0.0};
    double inlier_ratio = 0.0;
};

}  // namespace robotperception::contracts
