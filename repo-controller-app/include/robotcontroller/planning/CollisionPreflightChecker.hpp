// Non-RT capsule-vs-OBB / floor / self-collision & scene-freshness preflight checker (M-PLAN; F054, F061).
// Authority invariant: SafetyShield remains the final hard-RT actuator boundary.
#pragma once
#include "robotcontroller/jobs/JobManager.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotcontroller::planning {
enum class CollisionVerdict : uint8_t {
    CLEAR = 0, INVALID_INPUT = 1, SCENE_PARSE_ERROR = 2, SCENE_STALE = 3,
    FLOOR_COLLISION = 4, SELF_COLLISION = 5, OBB_COLLISION = 6
};
const char* ToString(CollisionVerdict verdict) noexcept;
struct SceneObbInBase {
    std::string obstacle_id, kind = "fixture";  // "table" | "fixture" | "workpiece" | "keepout"
    std::array<double, 3> center_base_mm{0.0, 0.0, 0.0}, half_extents_mm{10.0, 10.0, 10.0};
    std::array<double, 9> rot_base_from_local{1, 0, 0, 0, 1, 0, 0, 0, 1};
};
struct ValidatedSceneView {
    uint64_t ts_ns = 0, scene_revision = 0;
    std::vector<SceneObbInBase> obstacles_base;
    bool valid = false;
};
struct CapsuleRadiiConfig {
    static constexpr double kMinRadiusMm = 1.0e-3;
    static constexpr double kMaxRadiusMm = 1000.0;
    std::array<double, 11> link_radii_mm{};
    std::size_t link_count = 0;  // 0 = legacy default per-link radii; >0 must equal arm DOF
    double track_radius_mm = 45.0, flange_radius_mm = 26.0, torch_radius_mm = 18.0;
    bool has_explicit_radii = false;
};
struct CollisionCheckConfig {
    double floor_z_mm = -250.0, safety_margin_mm = 8.0, workpiece_torch_clearance_mm = 1.5;
    uint64_t max_scene_age_ns = 2000000000ULL;
    std::size_t substeps_per_segment = 16;
    double max_tcp_substep_mm = 25.0;
    CapsuleRadiiConfig capsule_radii{};
};
struct CollisionReport {
    CollisionVerdict verdict = CollisionVerdict::INVALID_INPUT;
    std::string colliding_id;
    std::size_t segment_index = 0;
    int link_index = -1;
    double min_clearance_mm = 0.0;
};
bool ValidateCapsuleRadiiConfig(const CapsuleRadiiConfig& radii, std::size_t expected_arm_links) noexcept;
CollisionVerdict ParsePackageCapsuleRadiiYaml(const std::string& yaml_utf8, std::size_t expected_arm_links, CapsuleRadiiConfig& out_radii);
CollisionVerdict LoadPackageCapsuleRadiiFromYaml(const std::filesystem::path& yaml_path, std::size_t expected_arm_links, CapsuleRadiiConfig& out_radii);
CollisionVerdict ParseWorldSnapshotForPlanning(const std::string& world_json_utf8, ValidatedSceneView& out_scene);
double SegmentToObbDistanceMm(const std::array<double, 3>& p0_base_mm, const std::array<double, 3>& p1_base_mm, const SceneObbInBase& obb) noexcept;
CollisionReport CheckPoseCollisionFree(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const std::array<double, 6>& q_rad, const ValidatedSceneView& scene, uint64_t now_ns, const CollisionCheckConfig& cfg, bool allow_workpiece_proximity = false) noexcept;
CollisionReport CheckPoseCollisionFree11(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const std::array<double, 11>& q11, const ValidatedSceneView& scene, uint64_t now_ns, const CollisionCheckConfig& cfg, bool allow_workpiece_proximity = false) noexcept;
CollisionReport CheckPlansCollisionFree(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const std::vector<robotcore::trajectory::JointPtp6Plan>& plans, const std::vector<bool>& segment_is_weld, const ValidatedSceneView& scene, uint64_t now_ns, const CollisionCheckConfig& cfg) noexcept;
CollisionReport CheckPlansCollisionFreeN(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const std::vector<robotcore::trajectory::JointPtpNPlan>& plans, const std::vector<bool>& segment_is_weld, const ValidatedSceneView& scene, uint64_t now_ns, const CollisionCheckConfig& cfg) noexcept;
CollisionReport CheckStepTrajectoryCollisionFree(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const std::vector<jobs::DiscreteStepTrajectory>& trajectories, const std::vector<bool>& segment_is_weld, const ValidatedSceneView& scene, uint64_t now_ns, const CollisionCheckConfig& cfg) noexcept;
}  // namespace robotcontroller::planning
