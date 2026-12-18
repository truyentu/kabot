// Non-RT 2D laser profile joint detector & bounded Kalman seam tracker (M-PER; B13-U4).
// Zero dependency on repo-core-kernel or Hard-RT servo ABI; emits review_status="proposal" only.
#pragma once

#include "robotperception/scene_graph/WorldSnapshot.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robotperception::laser {

enum class LaserJointType : uint8_t { AUTO = 0, V_GROOVE = 1, LAP_JOINT = 2, FILLET_JOINT = 3 };
const char* ToString(LaserJointType type) noexcept;

struct LaserPoint2D {
    double x_mm = 0.0, z_mm = 0.0, intensity = 1.0;
    bool valid = true;
};

struct LaserProfile2D {
    uint64_t ts_ns = 0;
    std::string frame_id = "laser_sensor";
    std::vector<LaserPoint2D> points;
};

struct LaserTrackerConfig {
    double roi_x_min_mm = -60.0, roi_x_max_mm = 60.0, roi_z_min_mm = -80.0, roi_z_max_mm = 80.0;
    std::size_t median_window = 5, ransac_min_inliers = 6;
    double outlier_sigma_k = 2.5, steger_sigma = 1.2;
    bool enable_steger = false;
    LaserJointType expected_joint = LaserJointType::AUTO;
    uint32_t ransac_iterations = 96, max_lost_frames = 3;
    double ransac_threshold_mm = 0.35, min_step_mm = 1.2, max_step_mm = 20.0;
    uint64_t rng_seed = 0xB1304BEEFULL;
    double process_noise_pos = 0.05, process_noise_vel = 2.0, measurement_noise_mm2 = 0.04;
    double latency_lookahead_s = 0.010, tracking_timeout_s = 0.150;
    double max_lateral_offset_mm = 5.0, max_height_offset_mm = 5.0, max_step_rate_mm_s = 30.0;
    std::array<double, 16> T_flange_sensor{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};

struct LaserJointFeature {
    LaserJointType joint_type = LaserJointType::AUTO;
    double root_x_mm = 0.0, root_z_mm = 0.0, gap_width_mm = 0.0, depth_mm = 0.0;
    double left_angle_deg = 0.0, right_angle_deg = 0.0, confidence = 0.0;
    bool valid = false;
};

struct BoundedSeamOffsetProposal {
    uint64_t ts_ns = 0;
    double filtered_x_mm = 0.0, filtered_z_mm = 0.0, vel_x_mm_s = 0.0, vel_z_mm_s = 0.0;
    double lateral_offset_mm = 0.0, height_offset_mm = 0.0, confidence = 0.0;
    std::array<double, 3> seam_point_base_mm{0.0, 0.0, 0.0};
    uint32_t lost_frames = 0;
    bool valid = false, tracking_lost = true, clamped = false;
    std::string review_status = "proposal";
};

bool ValidateLaserTrackerConfig(const LaserTrackerConfig& cfg) noexcept;
std::vector<LaserPoint2D> PreprocessLaserProfile(const LaserProfile2D& raw, const LaserTrackerConfig& cfg);
contracts::PerceptionStatus DetectLaserJoint(const LaserProfile2D& raw, const LaserTrackerConfig& cfg,
                                             LaserJointFeature& out_feature) noexcept;
LaserProfile2D GenerateSyntheticLaserProfile(LaserJointType type, uint64_t ts_ns, double root_x_mm,
                                             double root_z_mm, double spatter_ratio = 0.1, uint64_t seed = 0x5EE1ULL);
contracts::PerceptionStatus BuildSeamProposalFromLaserScan(
    const std::vector<LaserProfile2D>& profiles, const std::vector<std::array<double, 16>>& T_base_flange_seq,
    const std::array<double, 16>& T_base_workpiece, const LaserTrackerConfig& cfg, contracts::SeamProposal& io_proposal);

class LaserSeamTracker {
public:
    LaserSeamTracker() = default;
    contracts::PerceptionStatus Configure(const LaserTrackerConfig& cfg) noexcept;
    bool SetExpectedJoint(LaserJointType jt) noexcept;
    void Reset() noexcept;
    contracts::PerceptionStatus Step(const LaserProfile2D& profile, const std::array<double, 16>& T_base_flange,
                                     double nominal_x_mm, double nominal_z_mm, BoundedSeamOffsetProposal& out_proposal);
private:
    LaserTrackerConfig cfg_{};
    std::array<double, 2> x_state_{}, z_state_{};
    std::array<double, 4> px_{1, 0, 0, 10}, pz_{1, 0, 0, 10};
    uint64_t last_ts_ns_ = 0;
    double prev_lat_mm_ = 0.0, prev_hgt_mm_ = 0.0;
    uint32_t lost_frames_ = 0;
    bool initialized_ = false;
};

}  // namespace robotperception::laser
