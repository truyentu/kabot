// Clean-room Non-RT 3D Curved Groove Cross-Section Analyzer & Multi-Pass Layer Proposal Generator
// (M-PER; F064, F067, F068, F075; B18-U3). Zero repo-core-kernel / repo-hardware dependency;
// unconditionally emits review_status="proposal" and clamps adaptive trims to [-0.20, +0.20] (ADR-004).
#pragma once

#include "robotperception/policy/ModelRegistry.hpp"
#include "robotperception/scene_graph/WorldSnapshot.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotperception::pose_est {

inline constexpr double kMaxGrooveAdaptiveTrimRatio = 0.20;
inline constexpr std::size_t kMinGrooveStations = 3;
inline constexpr std::size_t kMaxGrooveStations = 32;

enum class GroovePassRole : uint8_t { ROOT = 0, FILL = 1, CAP = 2 };
const char* ToString(GroovePassRole role) noexcept;

struct CurvedGrooveProfileStation {
    uint64_t ts_ns = 0;
    std::array<double, 16> T_base_flange{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<std::array<double, 2>> points_xz_mm;
};

struct CurvedGrooveConfig {
    std::array<double, 16> T_flange_sensor{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double min_depth_mm = 2.0, max_depth_mm = 40.0;
    double max_root_gap_mm = 8.0, max_hi_lo_mm = 3.5;
    double nominal_bead_area_mm2 = 14.0, root_standoff_mm = 0.8;
    uint32_t max_passes = 8;
};

struct GrooveStationMeasurement {
    double arc_s_mm = 0.0, root_gap_mm = 0.0, depth_mm = 0.0, top_width_mm = 0.0;
    double area_mm2 = 0.0, hi_lo_mismatch_mm = 0.0;
    double travel_speed_trim_ratio = 0.0, wire_feed_trim_ratio = 0.0;
    bool trim_clamped = false;
    std::array<double, 3> root_wp_mm{}, root_base_mm{}, smoothed_knot_wp_mm{}, smoothed_knot_base_mm{};
    std::array<double, 3> surface_normal_wp{0.0, 0.0, 1.0}, seam_tangent_wp{1.0, 0.0, 0.0};
};

struct GroovePassProposal {
    uint32_t pass_index = 0;
    GroovePassRole role = GroovePassRole::ROOT;
    std::string pass_id = "pass_01", review_status = "proposal";
    double delta_y_mm = 0.0, delta_z_mm = 0.0, weave_amplitude_mm = 0.0;
    double travel_speed_trim_ratio = 0.0, wire_feed_trim_ratio = 0.0;
    bool trim_clamped = false;
};

struct CurvedGrooveProposal {
    std::string proposal_id = "cgroove_01", seam_id = "curved_groove_01", workpiece_frame_id = "workpiece";
    std::string review_status = "proposal", model_id = "curved_groove_multipass_v1";
    std::string model_version = "0.1.0", model_sha256{}, rollout_lane = "active", sensor_calibration_id = "default_identity";
    uint64_t ts_ns = 0, scene_revision = 0;
    std::array<double, 16> T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double total_arc_length_mm = 0.0, mean_area_mm2 = 0.0, max_root_gap_mm = 0.0, max_hi_lo_mm = 0.0;
    double confidence = 0.0, inference_ms = 0.0;
    std::vector<GrooveStationMeasurement> stations;
    std::vector<std::array<double, 3>> spline_knots_wp_mm, spline_knots_base_mm;
    std::vector<GroovePassProposal> passes;
};

std::vector<CurvedGrooveProfileStation> BuildSyntheticCurvedVGrooveScan(
    const std::array<double, 16>& T_base_workpiece, const std::array<double, 16>& T_flange_sensor,
    std::size_t station_count = 7, double radius_mm = 180.0, double sweep_deg = 45.0,
    double base_depth_mm = 8.0, double base_gap_mm = 1.6, double noise_sigma_mm = 0.04, uint64_t seed = 20261127ULL);

contracts::PerceptionStatus AnalyzeCurvedGrooveMultiPass(
    const std::vector<CurvedGrooveProfileStation>& stations, const std::array<double, 16>& T_base_workpiece,
    const CurvedGrooveConfig& cfg, CurvedGrooveProposal& io_proposal);

std::string HandleAnalyzeCurvedGrooveIpc(
    const std::string& req_payload_json, const std::string& cid, int64_t ts_ms, uint64_t now_ns,
    const std::filesystem::path& data_dir, const std::array<double, 16>& T_flange_sensor,
    const std::string& sensor_calib_id, const policy::ModelRegistry& registry, bool freeze_world_ts,
    scene_graph::WorldSnapshot& io_world, uint64_t& io_proposal_seq, bool& out_log_ok);

}  // namespace robotperception::pose_est
