/**
 * Non-RT Data Plane session & JSONL event logger (D7 OperatorEvent, D8 UiEvent,
 * D10 SafetyEvent + immutable critical_safety.jsonl). Passing ts_ns == 0 stamps
 * via clock_fn_() (CLOCK_MONOTONIC / steady_clock ns). Not internally locked;
 * Non-RT callers must serialize concurrent access. Retention archives old
 * non-safety logs via rename (zero file deletion/overwrite) and preserves safety logs.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotcontroller::dataplane {

using MonotonicClockFn = uint64_t (*)() noexcept;
uint64_t DefaultMonotonicNowNs() noexcept;

enum class LogStatus : uint8_t {
    OK = 0, NOT_OPEN = 1, ALREADY_OPEN = 2, INVALID_ARGUMENT = 3,
    NON_MONOTONIC_TIMESTAMP = 4, IO_ERROR = 5, PARSE_ERROR = 6
};
const char* ToString(LogStatus status) noexcept;

struct SessionConfig {
    std::string session_id, robot_package, tcp_id, operator_id, job_id;
    int64_t wall_clock_offset_ns = 0;
    bool compute_wall_offset = true;
};

struct OperatorEvent {
    uint64_t ts_ns = 0;
    std::string event, user_id, job_id, action, reason, correlation_id;
    int joint_idx = -1;
    double delta_rad = 0.0;
};

struct UiEvent {
    uint64_t ts_ns = 0;
    std::string event, type, correlation_id, outcome, detail;
};

struct SafetyEventRecord {
    uint64_t ts_ns = 0;
    std::string severity, violation, action, recovery_hint, correlation_id;
    uint16_t violation_code = 0;
    int joint_idx = -1;
    double limit_val = 0.0, actual_val = 0.0;
};

struct RetentionPolicy {
    std::size_t max_hot_sessions = 10;
    uint64_t hot_max_age_ns = 7ULL * 24ULL * 3600ULL * 1000000000ULL;
};

struct RetentionReport {
    std::size_t archived_files = 0, preserved_safety_files = 0;
};

struct SessionSummary {
    uint64_t started_ts_ns = 0, ended_ts_ns = 0;
    std::size_t operator_events = 0, ui_events = 0, safety_events = 0, interventions = 0;
};

class SessionEventLogger {
public:
    explicit SessionEventLogger(std::filesystem::path data_root,
                                MonotonicClockFn clock_fn = DefaultMonotonicNowNs);
    LogStatus OpenSession(const SessionConfig& cfg);
    LogStatus LogOperatorEvent(const OperatorEvent& ev);
    LogStatus LogUiEvent(const UiEvent& ev);
    LogStatus LogSafetyEvent(const SafetyEventRecord& ev);
    LogStatus CloseSession(SessionSummary* out_summary = nullptr);
    LogStatus ApplyRetention(const RetentionPolicy& policy, uint64_t now_ns, RetentionReport& out_report);
    bool IsOpen() const noexcept { return is_open_; }
    uint64_t NowNs() const noexcept { return clock_fn_(); }
    std::size_t DrainRecentEventTs(uint64_t* out, std::size_t cap) noexcept;
    const std::filesystem::path& SessionDir() const noexcept { return session_dir_; }
    std::filesystem::path CriticalSafetyLogPath() const { return data_root_ / "critical_safety.jsonl"; }
    SessionSummary CurrentSummary() const noexcept { return summary_; }
    static LogStatus ReadSafetyEventsJsonl(const std::filesystem::path& path, std::vector<SafetyEventRecord>& out);
    static LogStatus ReadOperatorEventsJsonl(const std::filesystem::path& path, std::vector<OperatorEvent>& out);
    static LogStatus ReadUiEventsJsonl(const std::filesystem::path& path, std::vector<UiEvent>& out);
private:
    std::filesystem::path data_root_, session_dir_;
    MonotonicClockFn clock_fn_;
    SessionConfig config_{};
    SessionSummary summary_{};
    uint64_t last_ts_ns_ = 0;
    std::array<uint64_t, 16> recent_ts_{}; std::size_t recent_ts_count_ = 0;
    int64_t wall_offset_ns_ = 0;
    bool is_open_ = false, have_ts_ = false;
};

}  // namespace robotcontroller::dataplane
