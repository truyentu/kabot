// Non-RT Data Plane D1 joint-state JSONL logger & DiskHealthMonitor (M-DATA / F069, F070, F073).
#pragma once
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace robotcontroller::dataplane {

struct JointStateRecord {
    uint64_t ts_ns = 0;
    uint32_t seq = 0;
    std::array<double, 6> q_rad{}, qd_rad_s{}, cmd_q_rad{};
    uint8_t safety_verdict = 0;
    uint16_t violation_code = 0;
    uint8_t active_joints = 6;
    uint16_t joint_kind_mask11 = 0;  // bit k=1 if PRISMATIC (SI m), 0 if REVOLUTE (rad)
    std::array<double, 11> q11{}, qd11{}, cmd_q11{};
};

struct DiskSpaceSample {
    uint64_t capacity_bytes = 0, available_bytes = 0;
    bool valid = false;
};

using DiskSpaceProbeFn = DiskSpaceSample (*)(const std::filesystem::path&) noexcept;
DiskSpaceSample DefaultDiskSpaceProbe(const std::filesystem::path& path) noexcept;

struct DiskGuardConfig {
    static constexpr uint64_t kMinChunkBytes = 512ULL, kMaxChunkBytes = 64ULL * 1024ULL * 1024ULL;
    double warn_usage_pct = 80.0;        // Emit DISK_WARNING when usage > warn_usage_pct
    double shed_d1_usage_pct = 90.0;     // Shed D1 (never D10 safety) when usage > shed_d1_usage_pct
    uint32_t d1_decimation_stride = 1, probe_every_n_writes = 32;
    uint64_t max_chunk_bytes = kMaxChunkBytes;
    bool compact_ndof_encoding = false;  // true => joint-state-d1/0.2 without 6+11 duplication
};

struct DataPlaneHealthSnapshot {
    uint64_t d1_records_written = 0, dropped_d1_records = 0, d1_records_decimated = 0, last_d1_ts_ns = 0;
    uint64_t disk_capacity_bytes = 0, disk_available_bytes = 0, d1_max_chunk_bytes = DiskGuardConfig::kMaxChunkBytes;
    double disk_usage_pct = 0.0;
    uint32_t d1_chunk_count = 0;
    bool disk_probe_valid = false, disk_warning_active = false, d1_shedding_active = false;
    bool safety_logging_protected = true, d1_compact_encoding = false;
    std::string disk_alert = "OK";  // "OK" or "DISK_WARNING"
    std::vector<std::string> d1_chunk_files;
};

class DiskHealthMonitor {
public:
    explicit DiskHealthMonitor(std::filesystem::path target_path, DiskGuardConfig cfg = {},
                               DiskSpaceProbeFn probe_fn = DefaultDiskSpaceProbe);
    bool IsConfigValid() const noexcept;
    DataPlaneHealthSnapshot Evaluate() noexcept;
    const DiskGuardConfig& Config() const noexcept { return cfg_; }
    const DataPlaneHealthSnapshot& LastSnapshot() const noexcept { return snap_; }
    std::string AlertCode() const { return snap_.disk_alert; }
private:
    std::filesystem::path target_path_;
    DiskGuardConfig cfg_{};
    DiskSpaceProbeFn probe_fn_ = DefaultDiskSpaceProbe;
    DataPlaneHealthSnapshot snap_{};
};

class JointStateLogger {
public:
    explicit JointStateLogger(std::filesystem::path session_dir, DiskGuardConfig cfg = {}, DiskSpaceProbeFn probe_fn = DefaultDiskSpaceProbe);
    ~JointStateLogger() noexcept;
    JointStateLogger(const JointStateLogger&) = delete;
    JointStateLogger& operator=(const JointStateLogger&) = delete;
    LogStatus AppendSample(const JointStateRecord& rec);
    DataPlaneHealthSnapshot RefreshDiskHealth() noexcept;
    DataPlaneHealthSnapshot Health() const noexcept { return health_; }
    const DiskHealthMonitor& Monitor() const noexcept { return monitor_; }
    LogStatus WriteHealthReport(const std::string& session_id) const;
    void Close() noexcept;
    std::filesystem::path JsonlPath() const { return session_dir_ / "joint_states.jsonl"; }
    std::filesystem::path CurrentChunkPath() const { return PartPath(session_dir_, current_part_index_); }
    std::filesystem::path HealthReportPath() const { return session_dir_ / "dataplane_health.json"; }
    static std::filesystem::path PartPath(const std::filesystem::path& session_dir, uint32_t part_index);
    static LogStatus ReadRecordsJsonl(const std::filesystem::path& path, std::vector<JointStateRecord>& out);
    static LogStatus ReadSessionRecordsJsonl(const std::filesystem::path& session_dir, std::vector<JointStateRecord>& out);
private:
    std::filesystem::path session_dir_; DiskHealthMonitor monitor_; std::ofstream stream_; DataPlaneHealthSnapshot health_{};
    uint64_t seen_samples_ = 0, write_attempts_ = 0, last_ts_ns_ = 0, current_part_bytes_ = 0;
    uint32_t current_part_index_ = 0; bool have_record_ = false, probed_once_ = false;
};

}  // namespace robotcontroller::dataplane
