// Non-RT robot package catalog scanner, append-only staged tool registry (tool-registry/0.1),
// and authoritative base->TCP FK ZYX pose helper (F002, F024, F026, F029).
#pragma once

#include "robotcontroller/jobs/JobManager.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <vector>

namespace robotcontroller::planning {

enum class CatalogStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, IO_ERROR = 2, PARSE_ERROR = 3,
    UNSUPPORTED_VERSION = 4, UNSUPPORTED_FRAME = 5, NOT_FOUND = 6, TOOL_MISMATCH = 7,
    REVISION_CONFLICT = 8, IDEMPOTENCY_KEY_REUSED = 9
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
    uint64_t tool_revision = 1;
    bool orientation_known = true;
    std::string orientation_source_sha256{};
};

struct ToolUpsertCasReceipt {
    uint64_t revision = 0, tool_revision = 0;
    std::string content_sha256, tool_content_sha256;
    bool idempotent_replay = false;
};

std::string ComputeToolEntrySha256(const ToolEntry& entry);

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
    CatalogStatus UpsertToolCas(const ToolEntry& entry, uint64_t expected_revision,
                                const std::string& expected_content_sha256,
                                const std::string& command_id,
                                ToolUpsertCasReceipt& out_receipt);
    CatalogStatus QueryUpsertReceipt(const std::string& command_id, ToolUpsertCasReceipt& out_receipt);
    CatalogStatus FindTool(const std::string& tcp_id, ToolEntry& out);
    CatalogStatus ListTools(std::vector<ToolEntry>& out);
    std::string ContentSha256();
    uint64_t Revision() const noexcept { std::lock_guard<std::mutex> lk(mtx_); return revision_; }
    std::filesystem::path ToolsDir() const { std::lock_guard<std::mutex> lk(mtx_); return tools_dir_; }

private:
    CatalogStatus LoadToolsFromDiskLocked();
    CatalogStatus WriteRevisionLocked(const std::vector<ToolEntry>& next_tools, uint64_t target_rev, bool strict_target,
                                      const std::string& cmd_id, const std::string& req_sha, const std::string& tcp_id, uint64_t& out_rev);
    std::string ContentSha256Locked() const;
    mutable std::mutex mtx_;
    std::filesystem::path packages_dir_, tools_dir_;
    std::vector<ToolEntry> persisted_tools_;
    ToolEntry certified_default_{};
    uint64_t revision_ = 0;
    bool disk_loaded_ = false, has_certified_default_ = false;
};

}  // namespace robotcontroller::planning
