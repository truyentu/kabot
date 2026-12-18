// Non-RT KSS §5.10.6.2 4-Pin External Root Calibration, 3-Pt External Offset, Fixed Stationary TCP
// & Append-Only Staged Workspace Zone Registry + Trajectory Zone Preflight (F028, F029, F052; B17-U4).
#pragma once
#include "robotcontroller/planning/RtcpWeldPlanner.hpp"
#include <robotcore/safety/WorkspaceZoneMonitor.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>
namespace robotcontroller::planning {
struct ExternalRoot4PinSample {
    std::array<double, 3> tcp_base_mm{0.0, 0.0, 0.0};
    double e1_rad = 0.0, e2_rad = 0.0;
};
struct ExternalRoot4PinPolicy {
    double min_pairwise_distance_mm = 20.0, min_triangle_angle_deg = 8.0;
    double max_rms_mm = 1.0, max_error_mm = 2.0, max_condition_number = 120.0;
    double min_pin_faceplate_z_mm = -5.0;
};
struct ExternalRoot4PinResult {
    std::array<double, 3> base_xyz_mm{0.0, 0.0, 0.0}, base_rpy_rad{0.0, 0.0, 0.0};
    std::array<double, 3> pin_faceplate_mm{0.0, 0.0, 0.0};
    std::array<double, 16> T_base_posroot{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double rms_error_mm = 0.0, max_error_mm = 0.0, condition_number = 0.0;
    std::size_t sample_count = 0;
};
struct ExternalOffset3PtResult {
    CalibratedFrameEntry frame{};
    std::array<double, 16> workpiece_mount{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::array<double, 3> origin_faceplate_mm{0.0, 0.0, 0.0};
};
struct FixedStationaryTcpResult {
    std::array<double, 3> pin_base_mm{0.0, 0.0, 0.0}, tool_xyz_flange_mm{0.0, 0.0, 0.0};
    double rms_residual_mm = 0.0, max_residual_mm = 0.0, condition_number = 0.0;
    std::size_t sample_count = 0;
};
struct TrajectoryZoneReport {
    robotcore::safety::ZoneVerdict verdict = robotcore::safety::ZoneVerdict::INVALID_CONFIG;
    uint8_t violated_zone_id = 0;
    robotcore::safety::MonitoredPointKind point_kind = robotcore::safety::MonitoredPointKind::NONE;
    int8_t violated_axis_index = -1;
    std::size_t violating_step = 0;
    double min_signed_margin = 0.0;
};
CalibrationStatus SolveExternalRoot4Pin(
    const robotcore::kinematics::PositionerConfigPod& pos_kin_cfg,
    const std::vector<ExternalRoot4PinSample>& samples,
    ExternalRoot4PinResult& out, const ExternalRoot4PinPolicy& policy = {}) noexcept;
CalibrationStatus SolveExternalRoot4PinFromJoints(
    const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& active_tool,
    const robotcore::kinematics::PositionerConfigPod& pos_kin_cfg,
    const std::vector<std::array<double, 8>>& joint8_samples_rad,
    ExternalRoot4PinResult& out, const ExternalRoot4PinPolicy& policy = {}) noexcept;
CalibrationStatus SolveExternalOffset3Pt(
    const std::string& frame_id, const robotcore::kinematics::PositionerConfigPod& calibrated_pos_cfg,
    const std::array<ExternalRoot4PinSample, 3>& points, ExternalOffset3PtResult& out);
CalibrationStatus SolveFixedStationaryTcp(
    const robotcore::config::RobotPackage& pkg, const std::vector<std::array<double, 6>>& joint_samples_rad,
    double max_rms_mm, FixedStationaryTcpResult& out,
    const std::array<double, 3>* known_tool_xyz_flange_mm = nullptr) noexcept;
class WorkspaceZoneRegistry {
public:
    WorkspaceZoneRegistry() = default;
    explicit WorkspaceZoneRegistry(std::filesystem::path zones_dir);
    void ConfigurePath(std::filesystem::path zones_dir);
    CalibrationStatus Save(const robotcore::safety::SafetyConfig& safety_cfg,
                           const robotcore::safety::WorkspaceZoneSetPod& zones,
                           const robotcore::kinematics::UrdfChain11Pod* ndof_chain = nullptr);
    CalibrationStatus LoadLatest(const robotcore::safety::SafetyConfig& safety_cfg,
                                 robotcore::safety::WorkspaceZoneSetPod& out_zones,
                                 const robotcore::kinematics::UrdfChain11Pod* ndof_chain = nullptr);
    uint64_t Revision() const noexcept { return revision_; }
private:
    std::filesystem::path dir_;
    uint64_t revision_ = 0;
};
TrajectoryZoneReport CheckTrajectoryWorkspaceZones(
    const robotcore::safety::SafetyConfig& safety_cfg, const jobs::ToolFrameSnapshot& active_tool,
    const robotcore::safety::WorkspaceZoneSetPod& zones, const std::vector<std::array<double, 11>>& q_steps,
    const std::array<double, 11>* optional_start_q = nullptr,
    const robotcore::kinematics::UrdfChain11Pod* ndof_chain = nullptr) noexcept;
TrajectoryZoneReport CheckTrajectoryWorkspaceZones6(
    const robotcore::safety::SafetyConfig& safety_cfg, const jobs::ToolFrameSnapshot& active_tool,
    const robotcore::safety::WorkspaceZoneSetPod& zones, const std::vector<std::array<double, 6>>& q_steps,
    const std::array<double, 6>* optional_start_q = nullptr,
    const std::array<double, 5>* optional_ext_q = nullptr) noexcept;
}  // namespace robotcontroller::planning
