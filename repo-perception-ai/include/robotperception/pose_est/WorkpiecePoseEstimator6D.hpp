// Non-RT 6-DoF metal workpiece pose estimator (Point-to-Plane Huber/Trimmed ICP) & calibrated scan stitcher (M-PER; F065).
// Zero dependency on repo-core-kernel or Hard-RT servo ABI; emits review_status="proposal" only (ADR-004).
#pragma once
#include "robotperception/laser/LaserSeamTracker.hpp"
#include "robotperception/scene_graph/WorldSnapshot.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace robotperception::pose_est {

struct OrientedPoint3D {
    std::array<double, 3> pos_mm{0.0, 0.0, 0.0};
    std::array<double, 3> normal{0.0, 0.0, 1.0};
};

struct WorkpiecePoseConfig {
    double voxel_size_mm = 2.0, corr_max_dist_mm = 60.0, huber_delta_mm = 1.5, trim_inlier_dist_mm = 2.5;
    double min_inlier_ratio = 0.55, max_rms_mm = 1.2;
    std::array<double, 3> aabb_min_mm{-2500.0, -2500.0, -500.0}, aabb_max_mm{2500.0, 2500.0, 2500.0};
    uint32_t max_icp_iterations = 45, coarse_yaw_starts = 12;
};

struct WorkpiecePoseProposal {
    std::string proposal_id = "wp6d_01", workpiece_frame_id = "workpiece", review_status = "proposal";
    std::string model_id = "icp_point_to_plane_6d_v1", model_version = "0.1.0", model_sha256{}, rollout_lane = "active";
    uint64_t ts_ns = 0, scene_revision = 0;
    std::array<double, 16> T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double rms_residual_mm = 0.0, inlier_ratio = 0.0, confidence = 0.0, inference_ms = 0.0;
    uint32_t iterations_used = 0;
    std::vector<std::array<double, 3>> seam_points_wp_mm, localized_seam_base_mm;
    bool valid = false;
};

bool ValidateWorkpiecePoseConfig(const WorkpiecePoseConfig& cfg) noexcept;
std::vector<std::array<double, 3>> CropAndVoxelDownsample(
    const std::vector<std::array<double, 3>>& raw_base_mm, const WorkpiecePoseConfig& cfg);
contracts::PerceptionStatus StitchCalibratedLaserProfiles(
    const std::vector<laser::LaserProfile2D>& profiles, const std::vector<std::array<double, 16>>& T_base_flange_seq,
    const std::array<double, 16>& T_flange_sensor, std::vector<std::array<double, 3>>& out_cloud_base_mm);
std::vector<OrientedPoint3D> BuildDefaultLBracketCadModel(
    double length_mm = 120.0, double width_mm = 80.0, double height_mm = 60.0);
std::vector<std::array<double, 3>> GenerateSyntheticWorkpieceScan6D(
    const std::vector<OrientedPoint3D>& cad_model_wp, const std::array<double, 16>& true_T_base_wp,
    double noise_sigma_mm, double specular_outlier_ratio, uint64_t seed = 0xB1603ULL);
contracts::PerceptionStatus EstimateWorkpiecePose6D(
    const std::vector<OrientedPoint3D>& cad_model_wp, const std::vector<std::array<double, 3>>& scan_base_mm,
    const std::array<double, 16>& initial_T_base_wp, const std::vector<std::array<double, 3>>& ref_seam_wp_mm,
    const WorkpiecePoseConfig& cfg, WorkpiecePoseProposal& io_proposal) noexcept;

}  // namespace robotperception::pose_est
