// Non-RT Data Plane D2 force/torque JSONL logger (ft-wrench-d2/0.1, V6-U6C / ADR-011).
#pragma once
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include <robotcontracts/abi_vla_v1.h>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace robotcontroller::dataplane {

struct ForceTorqueRecord {
    uint64_t ts_ns = 0;
    uint32_t seq = 0;
    uint32_t status_flags = FT_STATUS_VALID;
    std::array<double, 6> wrench_tcp_comp_n_nm{};
    std::array<double, 6> wrench_sensor_n_nm{};
    std::string frame = "tcp";
};

struct ForceTorqueStats {
    uint64_t records_written = 0;
    uint64_t fault_records = 0;
    uint64_t first_ts_ns = 0;
    uint64_t last_ts_ns = 0;
};

std::string FormatFtStatusFlags(uint32_t status_flags);
bool IsFtStatusFaultFlags(uint32_t status_flags) noexcept;

class ForceTorqueLogger {
public:
    explicit ForceTorqueLogger(std::filesystem::path session_dir);
    ~ForceTorqueLogger() noexcept;
    ForceTorqueLogger(const ForceTorqueLogger&) = delete;
    ForceTorqueLogger& operator=(const ForceTorqueLogger&) = delete;

    LogStatus AppendSample(const ForceTorqueRecord& rec);
    void Close() noexcept;

    std::filesystem::path JsonlPath() const { return session_dir_ / "force_d2.jsonl"; }
    ForceTorqueStats Stats() const noexcept { return stats_; }

    static ForceTorqueRecord FromAbiFeedback(const FtWrenchFeedbackV1& fb, uint64_t ts_ns,
                                             const char* frame = "tcp");
    static LogStatus ReadRecordsJsonl(const std::filesystem::path& path,
                                      std::vector<ForceTorqueRecord>& out);

private:
    std::filesystem::path session_dir_;
    std::ofstream stream_;
    ForceTorqueStats stats_{};
    uint64_t last_ts_ns_ = 0;
    bool have_record_ = false;
};

}  // namespace robotcontroller::dataplane
