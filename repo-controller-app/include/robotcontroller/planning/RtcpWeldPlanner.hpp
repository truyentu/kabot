// Non-RT 3-phase positioner calibration, 11-axis discrete executor & PA/1G RTCP weld planner (B14-U5).
#pragma once
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/FrameCalibrationSolver.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <robotcore/kinematics/PositionerKinematics.hpp>
#include <robotcore/rt/RtTrajectoryTrackerN.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>
namespace robotcontroller::planning {
enum class PosCalibPhase : uint8_t { IDLE = 0, POSITIONER_BASE = 1, WORKPIECE_FRAME = 2, VERIFICATION = 3 };
enum class PosCalibState : uint8_t { IDLE = 0, IN_PROGRESS = 1, COMPLETED = 2, CALIB_ERROR = 3 };
struct PosVerificationSample { double e1_rad = 0.0, e2_rad = 0.0, deviation_mm = 0.0; std::array<double, 3> tcp_base_mm{}, predicted_base_mm{}; };
struct PosCalibSnapshot {
    PosCalibPhase phase = PosCalibPhase::IDLE; PosCalibState state = PosCalibState::IDLE; std::size_t points_recorded = 0, points_required = 0;
    double max_verify_deviation_mm = 0.0, avg_verify_deviation_mm = 0.0, verify_tolerance_mm = 1.0;
    bool base_calibrated = false, workpiece_calibrated = false, verified = false; std::string detail;
};
struct PersistedPositionerCalib {
    std::array<double, 3> base_xyz_mm{}, base_rpy_rad{}; std::array<double, 16> workpiece_mount{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double max_verify_deviation_mm = 0.0; bool base_calibrated = false, workpiece_calibrated = false, verified = false;
};
class PositionerCalibrationSession {
public:
    CalibrationStatus Reset(const robotcore::config::RobotPackage& pkg); CalibrationStatus ApplyPersisted(const PersistedPositionerCalib& persisted);
    CalibrationStatus StartPhase(PosCalibPhase phase, double verify_tolerance_mm = 1.0, std::size_t verify_points = 4);
    CalibrationStatus RecordPoint(const std::array<double, 3>& tcp_base_mm, double e1_rad, double e2_rad);
    CalibrationStatus FinishPhase(PersistedPositionerCalib* out_persisted = nullptr); void Cancel() noexcept;
    const PosCalibSnapshot& Status() const noexcept { return status_; } const robotcore::kinematics::PositionerConfigPod& Config() const noexcept { return pos_cfg_; }
private:
    robotcore::kinematics::PositionerConfigPod pos_cfg_{}; PosCalibSnapshot status_{}; std::vector<std::array<double, 3>> pts_base_;
    std::vector<std::array<double, 2>> pts_ext_; std::vector<PosVerificationSample> verify_pts_; std::array<double, 3> verify_ref_fp_{}; bool configured_ = false;
};
class PositionerCalibRegistry {
public:
    PositionerCalibRegistry() = default; explicit PositionerCalibRegistry(std::filesystem::path calib_dir); void ConfigurePath(std::filesystem::path calib_dir);
    CalibrationStatus Save(const PersistedPositionerCalib& entry); CalibrationStatus LoadLatest(PersistedPositionerCalib& out); uint64_t Revision() const noexcept { return revision_; }
private: std::filesystem::path dir_; uint64_t revision_ = 0;
};
struct MultiAxisStepTrajectory {
    std::vector<std::array<double, 11>> q_steps, qd_steps; std::array<double, 11> start_q{};
    uint64_t cycle_ns = 1000000ULL; int32_t num_joints = 8; bool is_t1_compatible = false, valid = false;
};
class MultiAxisStepExecutor {
public:
    jobs::MotionStatus Init(const robotcore::config::RobotPackage& pkg, MultiAxisStepTrajectory traj, const std::array<double, 11>& current_q, bool is_t1_mode, double initial_override) noexcept;
    robotcore::rt::TrackerStatus Step(const std::array<double, 11>& fb_q, const std::array<double, 11>& fb_qd, double target_override, robotcore::rt::TrackerStepOutputN& out) noexcept;
    void Reset() noexcept { *this = MultiAxisStepExecutor{}; } bool IsInitialized() const noexcept { return initialized_; } bool IsFinished() const noexcept { return finished_; } std::size_t CurrentStepIndex() const noexcept;
private:
    MultiAxisStepTrajectory traj_{}; std::array<double, 11> q_min_{}, q_max_{}, qd_max_{}, qdd_max_{}, expected_q_{}, expected_qd_{}, end_q_{};
    double dt_s_ = 0.0, total_s_ = 0.0, tau_s_ = 0.0, alpha_ = 0.0; std::size_t nominal_idx_ = 0; bool initialized_ = false, finished_ = false, faulted_ = false, lockstep_ = false;
};
struct RtcpWeldPlanOutput {
    MultiAxisStepTrajectory trajectory; std::size_t seam_start_step = 0, seam_end_step = 0; double max_gravity_residual_deg = 0.0, max_tcp_speed_mm_s = 0.0;
    CollisionReport collision{CollisionVerdict::CLEAR, "", 0, -1, 0.0}; std::size_t wrist_override_steps = 0;
};
bool BuildPositionerConfigFromPackage(const robotcore::config::RobotPackage& pkg, robotcore::kinematics::PositionerConfigPod& out) noexcept;
CollisionReport CheckRtcpTrajectoryCollisionFree(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod& pos_cfg, const MultiAxisStepTrajectory& traj, std::size_t weld_start_step, std::size_t weld_end_step, const ValidatedSceneView& scene, uint64_t now_ns, const CollisionCheckConfig& cfg) noexcept;
jobs::MotionStatus PlanRtcpContinuousWeld(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod& pos_cfg, const std::vector<std::array<double, 3>>& seam_points_wp_mm, const std::array<double, 3>& seam_normal_wp, const welding::WeaveConfig& weave, const std::array<double, 11>& start_q11, double travel_speed_mm_s, bool is_t1_mode, RtcpWeldPlanOutput& out, const ValidatedSceneView* optional_scene = nullptr, uint64_t now_ns = 0ULL, const CollisionCheckConfig& col_cfg = {}, const std::vector<std::array<double, 3>>* optional_point_normals_wp = nullptr);
}  // namespace robotcontroller::planning
