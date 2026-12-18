// Non-RT 6D TCP ABC 2-point, 4-point+ Indirect Base Kabsch & Hand-Eye AX=XB solvers + staged sensor registry (F027-F029; B16-U4).
#pragma once
#include "robotcontroller/planning/FrameCalibrationSolver.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotcontroller::planning {

struct TcpOrientationAbcPolicy {
    double min_baseline_mm = 10.0, min_xy_angle_deg = 15.0, max_roundtrip_frobenius = 1.0e-12;
};
struct TcpOrientationAbcResult {
    std::array<double, 3> preserved_tcp_xyz_mm{0.0, 0.0, 0.0}, tcp_rpy_rad{0.0, 0.0, 0.0};
    std::array<double, 9> r_flange_tcp{1, 0, 0, 0, 1, 0, 0, 0, 1};
    double baseline_x_mm = 0.0, baseline_y_mm = 0.0, xy_angle_deg = 90.0, roundtrip_frobenius = 0.0;
};
struct BaseIndirectPolicy {
    double min_pairwise_distance_mm = 20.0, min_triangle_angle_deg = 10.0, max_error_mm = 1.5, max_condition_number = 80.0;
};
struct BaseIndirectResult {
    CalibratedFrameEntry frame{};
    std::array<double, 3> base_xyz_mm{0.0, 0.0, 0.0}, base_rpy_rad{0.0, 0.0, 0.0};
    std::vector<double> per_point_errors_mm;
    double rms_error_mm = 0.0, max_error_mm = 0.0, min_distance_mm = 0.0, min_angle_deg = 0.0, condition_number = 0.0;
};
struct HandEyePolicy {
    double max_rms_mm = 1.0, max_rot_residual_deg = 1.5, max_condition_number = 80.0;
};
struct PersistedSensorCalib {
    std::string sensor_id = "seam_laser_01", mount_frame = "flange";
    std::array<double, 16> T_flange_sensor{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double rms_residual_mm = 0.0, max_residual_mm = 0.0, max_rot_residual_deg = 0.0, condition_number = 0.0;
    std::size_t sample_count = 0;
    bool calibrated = false;
};

CalibrationStatus SolveTcpOrientationAbc2Point(
    const robotcore::config::RobotPackage& pkg, const std::array<double, 3>& preserved_tcp_xyz_mm,
    const std::array<double, 6>& q_ref_rad, const std::array<double, 6>& q_negx_rad,
    const std::array<double, 6>& q_negy_rad, TcpOrientationAbcResult& out,
    const TcpOrientationAbcPolicy& policy = {}) noexcept;

CalibrationStatus SolveBaseIndirectKabsch(
    const std::string& frame_id, const std::vector<std::array<double, 3>>& cad_points_wp_mm,
    const std::vector<std::array<double, 3>>& tcp_points_base_mm, BaseIndirectResult& out,
    const BaseIndirectPolicy& policy = {});

CalibrationStatus SolveHandEyeAxXb(
    const std::string& sensor_id, const std::vector<std::array<double, 16>>& t_base_flange_seq,
    const std::vector<std::array<double, 16>>& t_sensor_target_seq, PersistedSensorCalib& out,
    const HandEyePolicy& policy = {}) noexcept;

CalibrationStatus SolveHandEyeAxXbFromJoints(
    const robotcore::config::RobotPackage& pkg, const std::string& sensor_id,
    const std::vector<std::array<double, 6>>& joint_samples_rad,
    const std::vector<std::array<double, 16>>& t_sensor_target_seq, PersistedSensorCalib& out,
    const HandEyePolicy& policy = {}) noexcept;

class SensorCalibRegistry {
public:
    SensorCalibRegistry() = default;
    explicit SensorCalibRegistry(std::filesystem::path calib_dir);
    void ConfigurePath(std::filesystem::path calib_dir);
    CalibrationStatus Save(const PersistedSensorCalib& entry);
    CalibrationStatus LoadLatest(PersistedSensorCalib& out);
    uint64_t Revision() const noexcept { return revision_; }
private:
    std::filesystem::path dir_;
    uint64_t revision_ = 0;
};

}  // namespace robotcontroller::planning
