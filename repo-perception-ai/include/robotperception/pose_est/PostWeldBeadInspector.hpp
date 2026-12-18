// Clean-room Non-RT 3D Post-Weld Bead Profile Inspector & ISO 5817 Quality Proposal Generator
// (M-PER; F064, F070, F075, F080; B19-U3). Zero repo-core-kernel / repo-hardware dependency;
// unconditionally emits review_status="proposal" and clamps rework trims to [-0.20, +0.20] (ADR-004).
#pragma once

#include "robotperception/policy/ModelRegistry.hpp"
#include "robotperception/scene_graph/WorldSnapshot.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotperception::pose_est {

inline constexpr double kMaxBeadReworkTrimRatio = 0.20;
inline constexpr std::size_t kMinBeadStations = 3;
inline constexpr std::size_t kMaxBeadStations = 32;

enum class BeadQualityClass : uint8_t {
    PASS_QUALITY = 0,
    REWORK_CAP_PROPOSAL = 1,
    REJECT_DEFECT = 2
};
const char* ToString(BeadQualityClass cls) noexcept;

struct BeadProfileStation {
    uint64_t ts_ns = 0;
    std::array<double, 16> T_base_flange{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<std::array<double, 2>> points_xz_mm;
};

struct PostWeldBeadConfig {
    std::array<double, 16> T_flange_sensor{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double min_bead_width_mm = 2.5, max_bead_width_mm = 28.0;
    double min_reinforcement_mm = 0.35, max_reinforcement_mm = 3.20;
    double max_undercut_mm = 0.50, min_toe_angle_deg = 110.0;
    double max_pass_concavity_mm = 0.20, max_rework_concavity_mm = 2.00;
    double max_hi_lo_mm = 2.50, max_spatter_outlier_ratio = 0.40;
    double target_cap_reinforcement_mm = 1.40;
};

struct BeadStationMetrics {
    double arc_s_mm = 0.0, bead_width_mm = 0.0, reinforcement_height_mm = 0.0;
    double concavity_mm = 0.0, undercut_left_mm = 0.0, undercut_right_mm = 0.0;
    double toe_angle_left_deg = 180.0, toe_angle_right_deg = 180.0, hi_lo_mismatch_mm = 0.0;
    uint32_t spatter_outlier_count = 0;
    double spatter_outlier_ratio = 0.0;
    BeadQualityClass station_class = BeadQualityClass::PASS_QUALITY;
    std::array<double, 3> center_wp_mm{}, center_base_mm{}, surface_normal_wp{0.0, 0.0, 1.0};
};

struct PostWeldBeadProposal {
    std::string proposal_id = "beadqa_01", seam_id = "seam_01", workpiece_frame_id = "workpiece";
    std::string review_status = "proposal", defect_reason = "NONE";
    std::string model_id = "postweld_bead_inspector_v1", model_version = "0.1.0", model_sha256{};
    std::string rollout_lane = "active", sensor_calibration_id = "default_identity";
    uint64_t ts_ns = 0, scene_revision = 0;
    std::array<double, 16> T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    BeadQualityClass quality_class = BeadQualityClass::PASS_QUALITY;
    bool rework_permitted = false, trim_clamped = false;
    double total_arc_length_mm = 0.0, rework_start_s_mm = 0.0, rework_end_s_mm = 0.0;
    double mean_bead_width_mm = 0.0, min_reinforcement_mm = 0.0, max_reinforcement_mm = 0.0;
    double max_concavity_mm = 0.0, max_undercut_mm = 0.0, min_toe_angle_deg = 180.0;
    double max_spatter_outlier_ratio = 0.0, rework_travel_trim_ratio = 0.0, rework_wire_trim_ratio = 0.0;
    double confidence = 0.0, inference_ms = 0.0;
    std::vector<BeadStationMetrics> stations;
    std::vector<std::array<double, 3>> spline_knots_wp_mm, spline_knots_base_mm;
    std::vector<std::array<double, 3>> rework_knots_wp_mm, rework_knots_base_mm;
};

std::vector<BeadProfileStation> BuildSyntheticPostWeldBeadScan(
    const std::array<double, 16>& T_base_workpiece, const std::array<double, 16>& T_flange_sensor,
    const std::string& preset = "iso5817_pass", std::size_t station_count = 7,
    double seam_length_mm = 120.0, double spatter_outlier_ratio = 0.0,
    double noise_sigma_mm = 0.03, uint64_t seed = 20261129ULL);

contracts::PerceptionStatus InspectPostWeldBead(
    const std::vector<BeadProfileStation>& stations, const std::array<double, 16>& T_base_workpiece,
    const PostWeldBeadConfig& cfg, PostWeldBeadProposal& io_proposal);

std::string HandleInspectWeldBeadIpc(
    const std::string& req_payload_json, const std::string& cid, int64_t ts_ms, uint64_t now_ns,
    const std::filesystem::path& data_dir, const std::array<double, 16>& T_flange_sensor,
    const std::string& sensor_calib_id, const policy::ModelRegistry& registry, bool freeze_world_ts,
    scene_graph::WorldSnapshot& io_world, uint64_t& io_proposal_seq, bool& out_log_ok);

}  // namespace robotperception::pose_est
