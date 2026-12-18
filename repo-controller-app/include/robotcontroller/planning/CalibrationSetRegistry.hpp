// Non-RT 06-E Instance-Keyed Calibration SSoT Registry & Dual-CAS Transaction Store (R3B-W3-D1).
// Enforces instance isolation by binding_key_sha256, pure-content SHA-256 + monotonic revision CAS,
// command_id idempotency, crash-consistent active.json head, and safety qualification locks.
#pragma once

#include "robotcontroller/planning/AdvancedCalibrationSolvers.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>

namespace robotcontroller::planning {

class ITeachingJournalStorageOps;

enum class CalibrationPublishStatus : uint8_t {
    OK = 0, INVALID_PAYLOAD = 1, SAFETY_LOCK_VIOLATION = 2, BINDING_MISMATCH = 3,
    REVISION_CONFLICT = 4, DEPENDENCY_STALE = 5, IDEMPOTENCY_KEY_REUSED = 6,
    SAFETY_TCP_MISMATCH = 7, NOT_FOUND = 8, CORRUPT_REGISTRY = 9, IO_ERROR = 10
};

const char* ToString(CalibrationPublishStatus status) noexcept;
bool IsSupportedMountFrame(std::string_view mount_frame) noexcept;
std::string ComputeInstanceBindingKeySha256(std::string_view robot_instance_id,
                                            std::string_view hardware_serial_digest,
                                            uint64_t mount_revision);

struct CalibrationSetHead {
    std::string binding_key_sha256, content_sha256, tool_catalog_sha256, last_command_id;
    uint64_t revision = 0, tool_catalog_revision = 0, setup_revision = 0, maintenance_revision = 0;
};

struct CalibrationPreconditions {
    std::string active_binding_key_sha256, tool_catalog_sha256, cell_digest, active_tcp_id;
    uint64_t tool_catalog_revision = 0, setup_revision = 1, maintenance_revision = 0;
    robotcore::safety::SafetyConfig safety_cfg{};
    bool has_active_robot = false;
};

struct CalibrationPublishMutation {
    std::string calibration_kind, subject_id, frame_id, mount_frame;
    bool updates_tool = false, updates_frame = false, updates_sensor = false;
    ToolEntry tool{};
    CalibratedFrameEntry frame{};
    PersistedSensorCalib sensor{};
};

struct CalibrationPublishReceipt {
    std::string command_id, proposal_id, binding_key_sha256, calibration_kind, subject_id;
    uint64_t revision = 0;
    std::string content_sha256, artifact_sha256, receipt_json;
    bool idempotent_replay = false;
};

class CalibrationSetRegistry {
public:
    explicit CalibrationSetRegistry(std::filesystem::path tools_root,
                                    ITeachingJournalStorageOps* storage_ops = nullptr);
    ~CalibrationSetRegistry() noexcept;
    CalibrationSetRegistry(const CalibrationSetRegistry&) = delete;
    CalibrationSetRegistry& operator=(const CalibrationSetRegistry&) = delete;

    void ConfigureRoot(std::filesystem::path tools_root);
    std::filesystem::path ToolsRoot() const;
    static std::string GenesisContentSha256();

    CalibrationPublishStatus LoadHead(std::string_view binding_key_sha256,
                                      CalibrationSetHead& out_head,
                                      std::string* out_detail = nullptr) const;
    CalibrationPublishStatus PublishFromJson(std::string_view raw_publish_json,
                                             const CalibrationPreconditions& preconditions,
                                             ToolCatalogRegistry* opt_tool_catalog,
                                             CalibrationPublishMutation& out_mutation,
                                             CalibrationPublishReceipt& out_receipt,
                                             CalibrationSetHead& out_current_head,
                                             std::string& out_detail);
    CalibrationPublishStatus QueryReceipt(std::string_view binding_key_sha256,
                                          std::string_view command_id,
                                          CalibrationPublishReceipt& out_receipt,
                                          std::string* out_detail = nullptr) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace robotcontroller::planning
