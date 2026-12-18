// Non-RT TCP 4-point+ pivot SVD solver, Base/Workpiece 3-point SE(3) solver & staged frame registry (F027-F029; E5-U3).
#pragma once
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotcontroller::planning {
enum class CalibrationStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, INSUFFICIENT_POINTS = 2, FK_FAILED = 3, DEGENERATE_POSES = 4,
    HIGH_RESIDUAL = 5, INVALID_TRANSFORM = 6, IO_ERROR = 7, PARSE_ERROR = 8, UNSUPPORTED_VERSION = 9, NOT_FOUND = 10
};
const char* ToString(CalibrationStatus status) noexcept;
struct TcpCalibrationResult {
    std::array<double, 3> tcp_xyz_mm{0.0, 0.0, 0.0}, pivot_base_mm{0.0, 0.0, 0.0};
    double rms_residual_mm = 0.0, max_residual_mm = 0.0, condition_number = 0.0;
};
struct CalibratedFrameEntry {
    std::string frame_id, parent_id = "base", description;
    std::array<double, 16> transform_parent_to_frame{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};
CalibrationStatus SolveTcpPivotCalibration(const robotcore::config::RobotPackage& pkg, const std::vector<std::array<double, 6>>& joint_samples_rad, double max_rms_residual_mm, TcpCalibrationResult& out) noexcept;
CalibrationStatus SolveWorkpieceFrame3Point(const std::string& frame_id, const std::array<double, 3>& origin_base_mm, const std::array<double, 3>& plus_x_base_mm, const std::array<double, 3>& plus_xy_base_mm, CalibratedFrameEntry& out);
class FrameCatalogRegistry {
public:
    static constexpr std::size_t kMaxFrames = 64;
    FrameCatalogRegistry() = default;
    explicit FrameCatalogRegistry(std::filesystem::path frames_dir);
    void ConfigurePath(std::filesystem::path frames_dir);
    CalibrationStatus LoadFromDisk();
    CalibrationStatus UpsertFrame(const CalibratedFrameEntry& entry);
    CalibrationStatus FindFrame(const std::string& frame_id, CalibratedFrameEntry& out);
    CalibrationStatus ListFrames(std::vector<CalibratedFrameEntry>& out);
    uint64_t Revision() const noexcept { return revision_; }
private:
    std::filesystem::path frames_dir_;
    std::vector<CalibratedFrameEntry> frames_;
    uint64_t revision_ = 0;
    bool loaded_ = false;
};
}  // namespace robotcontroller::planning
