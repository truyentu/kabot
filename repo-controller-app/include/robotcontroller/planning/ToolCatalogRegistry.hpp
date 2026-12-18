// Non-RT robot package catalog scanner, append-only staged tool registry (tool-registry/0.1),
// and authoritative base->TCP FK ZYX pose helper (F002, F024, F026, F029).
#pragma once

#include "robotcontroller/jobs/JobManager.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotcontroller::planning {

enum class CatalogStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, IO_ERROR = 2, PARSE_ERROR = 3,
    UNSUPPORTED_VERSION = 4, UNSUPPORTED_FRAME = 5, NOT_FOUND = 6, TOOL_MISMATCH = 7
};

const char* ToString(CatalogStatus status) noexcept;
bool IsSafeCatalogId(const std::string& s) noexcept;

struct RobotCatalogEntry {
    std::string model_id, robot_name;
    int num_joints = 0;
    bool has_jerk_limits = false;
    std::array<double, 3> default_tcp_xyz_mm{}, default_tcp_rpy_rad{};
    int arm_dof = 6, num_external_axes = 0;
    uint16_t joint_kind_mask11 = 0;
};

struct ToolEntry {
    std::string tcp_id, frame_id = "base", description;
    std::array<double, 3> tcp_xyz_mm{}, tcp_rpy_rad{};
};

bool MatchesCertifiedSafetyTcp(const std::array<double, 3>& tcp_xyz_mm,
                               const std::array<double, 3>& tcp_rpy_rad,
                               const robotcore::safety::SafetyConfig& safety_cfg) noexcept;

bool ComputeAuthoritativeTcpPose(const robotcore::config::RobotPackage& pkg,
                                 const jobs::ToolFrameSnapshot& active_tool,
                                 const std::array<double, 6>& q_rad,
                                 std::array<double, 3>& out_xyz_mm,
                                 std::array<double, 3>& out_rpy_rad) noexcept;

class ToolCatalogRegistry {
public:
    static constexpr std::size_t kMaxTools = 64;
    ToolCatalogRegistry() = default;
    ToolCatalogRegistry(std::filesystem::path packages_dir, std::filesystem::path tools_dir);

    void ConfigurePaths(std::filesystem::path packages_dir, std::filesystem::path tools_dir);
    CatalogStatus ScanRobotCatalog(std::vector<RobotCatalogEntry>& out) const;
    CatalogStatus LoadToolsFromDisk();
    CatalogStatus VerifyPersistedToolMatchesPackage(const std::filesystem::path& yaml_path, const std::string& tcp_id);
    void SyncCertifiedDefaultTool(const jobs::ToolFrameSnapshot& certified_tool);
    CatalogStatus UpsertTool(const ToolEntry& entry);
    CatalogStatus FindTool(const std::string& tcp_id, ToolEntry& out);
    CatalogStatus ListTools(std::vector<ToolEntry>& out);
    uint64_t Revision() const noexcept { return revision_; }
    const std::filesystem::path& ToolsDir() const noexcept { return tools_dir_; }

private:
    std::filesystem::path packages_dir_, tools_dir_;
    std::vector<ToolEntry> persisted_tools_;
    ToolEntry certified_default_{};
    uint64_t revision_ = 0;
    bool disk_loaded_ = false, has_certified_default_ = false;
};

}  // namespace robotcontroller::planning
