// Non-RT Data Plane D3 weld process JSONL logger & session report writer (M-DATA / F070, E4-U3).
#pragma once
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include "robotcontroller/welding/WeldProcessTypes.hpp"
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace robotcontroller::dataplane {
struct WeldProcessRecord {
    uint64_t ts_ns = 0; uint32_t seq = 0;
    welding::WeldState state = welding::WeldState::IDLE;
    welding::WeldFaultCode fault_code = welding::WeldFaultCode::NONE;
    bool arc_on = false, gas_valve_on = false, weave_active = false, dry_run = false;
    double requested_wire_feed_mm_min = 0.0, measured_wire_feed_mm_min = 0.0;
    double requested_voltage_v = 0.0, measured_voltage_v = 0.0;
    double requested_current_a = 0.0, measured_current_a = 0.0;
    double requested_travel_speed_mm_s = 0.0, weave_amplitude_mm = 0.0;
};
struct WeldSessionReport {
    std::string session_id, recipe_id, job_id, provenance_hash;
    uint64_t started_ts_ns = 0, ended_ts_ns = 0, records_logged = 0, arc_on_cycles = 0, fault_aborts = 0;
    double arc_on_time_s = 0.0, estimated_weld_length_m = 0.0;
    std::vector<std::string> missing_streams{"force_d2", "camera_d4", "imu_d5", "audio_d6"};
};
class WeldProcessLogger {
public:
    explicit WeldProcessLogger(std::filesystem::path session_dir);
    ~WeldProcessLogger() noexcept;
    WeldProcessLogger(const WeldProcessLogger&) = delete;
    WeldProcessLogger& operator=(const WeldProcessLogger&) = delete;
    LogStatus AppendRecord(const WeldProcessRecord& rec, uint64_t cycle_ns = 1000000ULL);
    LogStatus WriteSessionReport(const std::string& session_id, const std::string& recipe_id, const std::string& job_id, const std::string& provenance_hash) const;
    void Close() noexcept;
    std::filesystem::path JsonlPath() const { return session_dir_ / "weld_process.jsonl"; }
    std::filesystem::path ReportPath() const { return session_dir_ / "weld_session_report.json"; }
    WeldSessionReport CurrentStats() const { return stats_; }
    static LogStatus ReadRecordsJsonl(const std::filesystem::path& path, std::vector<WeldProcessRecord>& out);
private:
    std::filesystem::path session_dir_; std::ofstream stream_; WeldSessionReport stats_{};
    uint64_t last_ts_ns_ = 0; welding::WeldState prev_state_ = welding::WeldState::IDLE; bool have_record_ = false;
};
}  // namespace robotcontroller::dataplane
