#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <fstream>
#include <string_view>
#include <utility>

namespace robotcontroller::dataplane {
namespace {

bool IsValidSessionId(const std::string& id) noexcept {
    if (id.empty() || id.size() > 128u) return false;
    for (unsigned char ch : id) {
        const bool ok = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                        (ch >= '0' && ch <= '9') || ch == '_' || ch == '-';
        if (!ok) return false;
    }
    return true;
}

bool AppendJsonLine(const std::filesystem::path& path, const nlohmann::json& j) {
    const std::string s = j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    std::ofstream out(path, std::ios::binary | std::ios::app);
    if (!out.is_open()) return false;
    out << s << '\n';
    out.flush();
    return out.good();
}

bool WriteJsonFile(const std::filesystem::path& path, const nlohmann::json& j) {
    const std::string s = j.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) return false;
    out << s << '\n';
    out.flush();
    return out.good();
}

bool TouchAppendable(const std::filesystem::path& path) {
    std::ofstream out(path, std::ios::binary | std::ios::app);
    return out.is_open() && out.good();
}

bool CheckOptionalRegularFile(const std::filesystem::path& path, bool& present) noexcept {
    std::error_code ec;
    const auto st = std::filesystem::symlink_status(path, ec);
    if (st.type() == std::filesystem::file_type::not_found) { present = false; return true; }
    if (ec) return false;
    present = (st.type() == std::filesystem::file_type::regular);
    return present;
}

bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_string()) return false;
    out = it->get<std::string>();
    return true;
}

bool OptStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    if (it == j.end()) { out.clear(); return true; }
    if (!it->is_string()) return false;
    out = it->get<std::string>();
    return true;
}

bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_unsigned()) return false;
    out = it->get<uint64_t>();
    return true;
}

bool OptU16(const nlohmann::json& j, const char* k, uint16_t& out) {
    const auto it = j.find(k);
    if (it == j.end()) { out = 0; return true; }
    if (!it->is_number_unsigned()) return false;
    const uint64_t v = it->get<uint64_t>();
    if (v > UINT16_MAX) return false;
    out = static_cast<uint16_t>(v);
    return true;
}

bool OptInt(const nlohmann::json& j, const char* k, int& out, int def) {
    const auto it = j.find(k);
    if (it == j.end()) { out = def; return true; }
    if (!it->is_number_integer()) return false;
    const int64_t v = it->get<int64_t>();
    if (v < INT_MIN || v > INT_MAX) return false;
    out = static_cast<int>(v);
    return true;
}

bool OptFinite(const nlohmann::json& j, const char* k, double& out) {
    const auto it = j.find(k);
    if (it == j.end()) { out = 0.0; return true; }
    if (!it->is_number()) return false;
    const double v = it->get<double>();
    if (!std::isfinite(v)) return false;
    out = v;
    return true;
}

template <typename T, typename Fn>
LogStatus ReadJsonlRows(const std::filesystem::path& path, std::vector<T>& out, Fn parse_row) {
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) return LogStatus::IO_ERROR;
    std::vector<T> parsed;
    for (std::string line; std::getline(in, line);) {
        if (line.empty()) continue;
        const auto j = nlohmann::json::parse(line, nullptr, false);
        T rec{};
        if (j.is_discarded() || !j.is_object() || !parse_row(j, rec)) return LogStatus::PARSE_ERROR;
        parsed.push_back(std::move(rec));
    }
    if (in.bad()) return LogStatus::IO_ERROR;
    out = std::move(parsed);
    return LogStatus::OK;
}

nlohmann::json BuildMetaJson(const SessionConfig& cfg, int64_t wall_offset_ns,
                             const SessionSummary& sum, const char* status_str) {
    const double dur_s = (sum.ended_ts_ns > sum.started_ts_ns)
                             ? static_cast<double>(sum.ended_ts_ns - sum.started_ts_ns) * 1e-9 : 0.0;
    return nlohmann::json{
        {"schema_version", "session/1.0"}, {"session_id", cfg.session_id}, {"status", status_str},
        {"started_ts_ns", sum.started_ts_ns}, {"ended_ts_ns", sum.ended_ts_ns}, {"duration_s", dur_s},
        {"wall_clock_offset_ns", wall_offset_ns}, {"robot_package", cfg.robot_package},
        {"tcp_id", cfg.tcp_id}, {"operator_id", cfg.operator_id},
        {"job_id", cfg.job_id}, {"intervention_count", sum.interventions}};
}

}  // namespace

uint64_t DefaultMonotonicNowNs() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

const char* ToString(LogStatus s) noexcept {
    switch (s) {
        case LogStatus::OK: return "OK";
        case LogStatus::NOT_OPEN: return "NOT_OPEN";
        case LogStatus::ALREADY_OPEN: return "ALREADY_OPEN";
        case LogStatus::INVALID_ARGUMENT: return "INVALID_ARGUMENT";
        case LogStatus::NON_MONOTONIC_TIMESTAMP: return "NON_MONOTONIC_TIMESTAMP";
        case LogStatus::IO_ERROR: return "IO_ERROR";
        case LogStatus::PARSE_ERROR: return "PARSE_ERROR";
    }
    return "UNKNOWN";
}

SessionEventLogger::SessionEventLogger(std::filesystem::path data_root, MonotonicClockFn clock_fn)
    : data_root_(std::move(data_root)),
      clock_fn_(clock_fn != nullptr ? clock_fn : DefaultMonotonicNowNs) {}

std::size_t SessionEventLogger::DrainRecentEventTs(uint64_t* out, std::size_t cap) noexcept {
    if (out == nullptr || cap == 0u) {
        recent_ts_count_ = 0;
        return 0u;
    }
    const std::size_t n = std::min(recent_ts_count_, cap);
    for (std::size_t i = 0; i < n; ++i) out[i] = recent_ts_[i];
    recent_ts_count_ = 0;
    return n;
}

LogStatus SessionEventLogger::OpenSession(const SessionConfig& cfg) {
    if (is_open_) return LogStatus::ALREADY_OPEN;
    if (data_root_.empty() || !IsValidSessionId(cfg.session_id)) return LogStatus::INVALID_ARGUMENT;
    const uint64_t start_ns = clock_fn_();
    if (have_ts_ && start_ns < last_ts_ns_) return LogStatus::NON_MONOTONIC_TIMESTAMP;

    std::error_code ec;
    std::filesystem::create_directories(data_root_, ec);
    if (ec || !std::filesystem::is_directory(data_root_, ec)) return LogStatus::IO_ERROR;

    const auto candidate_dir = data_root_ / "sessions" / cfg.session_id;
    const auto archived_dir = data_root_ / "cold_archive" / cfg.session_id;
    const bool sess_exists = std::filesystem::exists(candidate_dir, ec);
    if (ec) return LogStatus::IO_ERROR;
    const bool arch_exists = std::filesystem::exists(archived_dir, ec);
    if (ec) return LogStatus::IO_ERROR;
    if (sess_exists || arch_exists) return LogStatus::INVALID_ARGUMENT;

    std::filesystem::create_directories(candidate_dir, ec);
    if (ec || !std::filesystem::is_directory(candidate_dir, ec)) return LogStatus::IO_ERROR;
    if (!TouchAppendable(CriticalSafetyLogPath()) ||
        !TouchAppendable(candidate_dir / "safety_events.jsonl") ||
        !TouchAppendable(candidate_dir / "operator_events.jsonl") ||
        !TouchAppendable(candidate_dir / "ui_events.jsonl")) return LogStatus::IO_ERROR;

    int64_t wall_offset = cfg.wall_clock_offset_ns;
    if (cfg.compute_wall_offset) {
        const auto wall_now = std::chrono::system_clock::now().time_since_epoch();
        const auto wall_u64 = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(wall_now).count());
        wall_offset = static_cast<int64_t>(wall_u64 - start_ns);
    }

    SessionSummary init_sum{start_ns, 0, 0, 0, 0, 0};
    if (!WriteJsonFile(candidate_dir / "meta.json", BuildMetaJson(cfg, wall_offset, init_sum, "active"))) {
        return LogStatus::IO_ERROR;
    }
    config_ = cfg;
    session_dir_ = candidate_dir;
    summary_ = init_sum;
    wall_offset_ns_ = wall_offset;
    last_ts_ns_ = start_ns;
    recent_ts_count_ = 0;
    have_ts_ = true;
    is_open_ = true;
    return LogStatus::OK;
}

LogStatus SessionEventLogger::LogOperatorEvent(const OperatorEvent& ev) {
    if (!is_open_) return LogStatus::NOT_OPEN;
    if (ev.event.empty() || !std::isfinite(ev.delta_rad)) return LogStatus::INVALID_ARGUMENT;
    const uint64_t ts = (ev.ts_ns != 0u) ? ev.ts_ns : clock_fn_();
    if (have_ts_ && ts < last_ts_ns_) return LogStatus::NON_MONOTONIC_TIMESTAMP;

    const nlohmann::json line{
        {"schema_version", "operator-event/1.0"}, {"ts_ns", ts}, {"session_id", config_.session_id},
        {"event", ev.event}, {"user_id", ev.user_id},
        {"job_id", ev.job_id.empty() ? config_.job_id : ev.job_id}, {"action", ev.action},
        {"reason", ev.reason}, {"joint_idx", ev.joint_idx}, {"delta_rad", ev.delta_rad},
        {"correlation_id", ev.correlation_id}};
    if (!AppendJsonLine(session_dir_ / "operator_events.jsonl", line)) return LogStatus::IO_ERROR;
    last_ts_ns_ = ts;
    if (recent_ts_count_ < recent_ts_.size()) recent_ts_[recent_ts_count_++] = ts;
    else recent_ts_.back() = ts;
    have_ts_ = true;
    ++summary_.operator_events;
    if (ev.event == "operator_intervention") ++summary_.interventions;
    return LogStatus::OK;
}

LogStatus SessionEventLogger::LogUiEvent(const UiEvent& ev) {
    if (!is_open_) return LogStatus::NOT_OPEN;
    if (ev.event.empty()) return LogStatus::INVALID_ARGUMENT;
    const uint64_t ts = (ev.ts_ns != 0u) ? ev.ts_ns : clock_fn_();
    if (have_ts_ && ts < last_ts_ns_) return LogStatus::NON_MONOTONIC_TIMESTAMP;

    const nlohmann::json line{
        {"schema_version", "ui-event/1.0"}, {"ts_ns", ts}, {"session_id", config_.session_id},
        {"event", ev.event}, {"type", ev.type}, {"correlation_id", ev.correlation_id},
        {"outcome", ev.outcome}, {"detail", ev.detail}};
    if (!AppendJsonLine(session_dir_ / "ui_events.jsonl", line)) return LogStatus::IO_ERROR;
    last_ts_ns_ = ts;
    if (recent_ts_count_ < recent_ts_.size()) recent_ts_[recent_ts_count_++] = ts;
    else recent_ts_.back() = ts;
    have_ts_ = true;
    ++summary_.ui_events;
    return LogStatus::OK;
}

LogStatus SessionEventLogger::LogSafetyEvent(const SafetyEventRecord& ev) {
    if (data_root_.empty() || ev.severity.empty() || ev.violation.empty() ||
        ev.action.empty() || !std::isfinite(ev.limit_val) || !std::isfinite(ev.actual_val)) {
        return LogStatus::INVALID_ARGUMENT;
    }
    const uint64_t ts = (ev.ts_ns != 0u) ? ev.ts_ns : clock_fn_();
    if (have_ts_ && ts < last_ts_ns_) return LogStatus::NON_MONOTONIC_TIMESTAMP;

    std::error_code ec;
    std::filesystem::create_directories(data_root_, ec);
    if (ec || !std::filesystem::is_directory(data_root_, ec)) return LogStatus::IO_ERROR;

    const nlohmann::json line{
        {"schema_version", "safety-event/1.0"}, {"ts_ns", ts},
        {"session_id", is_open_ ? config_.session_id : std::string("")},
        {"severity", ev.severity}, {"violation", ev.violation},
        {"violation_code", ev.violation_code}, {"joint_idx", ev.joint_idx},
        {"limit_val", ev.limit_val}, {"actual_val", ev.actual_val},
        {"action", ev.action}, {"recovery_hint", ev.recovery_hint},
        {"correlation_id", ev.correlation_id}};
    if (!AppendJsonLine(CriticalSafetyLogPath(), line)) return LogStatus::IO_ERROR;
    last_ts_ns_ = ts;
    have_ts_ = true;
    if (is_open_) {
        if (!AppendJsonLine(session_dir_ / "safety_events.jsonl", line)) return LogStatus::IO_ERROR;
        if (recent_ts_count_ < recent_ts_.size()) recent_ts_[recent_ts_count_++] = ts;
        else recent_ts_.back() = ts;
        ++summary_.safety_events;
    }
    return LogStatus::OK;
}

LogStatus SessionEventLogger::CloseSession(SessionSummary* out_summary) {
    if (!is_open_) return LogStatus::NOT_OPEN;
    const uint64_t end_ns = clock_fn_();
    if ((have_ts_ && end_ns < last_ts_ns_) || end_ns < summary_.started_ts_ns) {
        return LogStatus::NON_MONOTONIC_TIMESTAMP;
    }
    SessionSummary draft = summary_;
    draft.ended_ts_ns = end_ns;
    const double hrs = (end_ns > draft.started_ts_ns)
                           ? static_cast<double>(end_ns - draft.started_ts_ns) / 3.6e12 : 0.0;
    const double rate = (hrs > 0.0) ? static_cast<double>(draft.interventions) / hrs : 0.0;

    const nlohmann::json summary_json{
        {"schema_version", "summary/1.0"}, {"session_id", config_.session_id},
        {"started_ts_ns", draft.started_ts_ns}, {"ended_ts_ns", draft.ended_ts_ns},
        {"totals", {{"operator_events", draft.operator_events}, {"ui_events", draft.ui_events},
                    {"safety_events", draft.safety_events}, {"intervention_count", draft.interventions},
                    {"intervention_rate_per_hour", rate}}}};
    if (!WriteJsonFile(session_dir_ / "summary.json", summary_json) ||
        !WriteJsonFile(session_dir_ / "meta.json", BuildMetaJson(config_, wall_offset_ns_, draft, "closed"))) {
        return LogStatus::IO_ERROR;
    }
    summary_ = draft;
    last_ts_ns_ = end_ns;
    recent_ts_count_ = 0;
    have_ts_ = true;
    is_open_ = false;
    if (out_summary != nullptr) *out_summary = summary_;
    return LogStatus::OK;
}

LogStatus SessionEventLogger::ApplyRetention(const RetentionPolicy& policy, uint64_t now_ns,
                                             RetentionReport& out_report) {
    out_report = {};
    if (data_root_.empty()) return LogStatus::INVALID_ARGUMENT;
    std::error_code ec;
    const bool root_exists = std::filesystem::exists(data_root_, ec);
    if (ec) return LogStatus::IO_ERROR;
    if (!root_exists) return LogStatus::OK;
    if (!std::filesystem::is_directory(data_root_, ec) || ec) return LogStatus::IO_ERROR;

    bool has_crit = false;
    if (!CheckOptionalRegularFile(CriticalSafetyLogPath(), has_crit)) return LogStatus::IO_ERROR;
    if (has_crit) ++out_report.preserved_safety_files;

    const auto sessions_root = data_root_ / "sessions";
    const bool has_sessions = std::filesystem::exists(sessions_root, ec);
    if (ec) return LogStatus::IO_ERROR;
    if (!has_sessions) return LogStatus::OK;
    if (!std::filesystem::is_directory(sessions_root, ec) || ec) return LogStatus::IO_ERROR;

    struct SessionEntry { uint64_t started_ns = 0; std::string session_id; std::filesystem::path dir; };
    std::vector<SessionEntry> closed_sessions;
    std::filesystem::directory_iterator it(sessions_root, ec);
    if (ec) return LogStatus::IO_ERROR;
    for (const std::filesystem::directory_iterator end; it != end; it.increment(ec)) {
        if (ec) return LogStatus::IO_ERROR;
        const bool is_dir = it->is_directory(ec);
        if (ec) return LogStatus::IO_ERROR;
        if (!is_dir) continue;
        const auto entry_path = it->path();
        bool has_sess_safe = false;
        if (!CheckOptionalRegularFile(entry_path / "safety_events.jsonl", has_sess_safe)) return LogStatus::IO_ERROR;
        if (has_sess_safe) ++out_report.preserved_safety_files;
        if (is_open_ && entry_path == session_dir_) continue;

        const std::string dir_id = entry_path.filename().string();
        if (!IsValidSessionId(dir_id)) return LogStatus::PARSE_ERROR;
        const auto meta_path = entry_path / "meta.json";
        if (!std::filesystem::exists(meta_path, ec)) { if (ec) return LogStatus::IO_ERROR; continue; }
        std::ifstream meta_in(meta_path, std::ios::binary);
        if (!meta_in.is_open()) return LogStatus::IO_ERROR;
        const auto meta = nlohmann::json::parse(meta_in, nullptr, false);
        std::string status_str, meta_sid;
        uint64_t started_ns = 0;
        if (meta.is_discarded() || !meta.is_object() || !ReqStr(meta, "status", status_str) ||
            !ReqStr(meta, "session_id", meta_sid) || !ReqU64(meta, "started_ts_ns", started_ns) ||
            meta_sid != dir_id) return LogStatus::PARSE_ERROR;
        if (status_str == "closed") closed_sessions.push_back({started_ns, dir_id, entry_path});
    }
    if (ec) return LogStatus::IO_ERROR;

    std::sort(closed_sessions.begin(), closed_sessions.end(),
              [](const SessionEntry& a, const SessionEntry& b) {
                  return (a.started_ns != b.started_ns) ? (a.started_ns > b.started_ns) : (a.session_id > b.session_id);
              });

    auto parse_d1_part = [](const std::string& fn, uint32_t& out_idx) noexcept -> bool {
        const std::string_view pfx = "joint_states.part", sfx = ".jsonl";
        if (fn.size() <= pfx.size() + sfx.size() || fn.compare(0, pfx.size(), pfx) != 0 ||
            fn.compare(fn.size() - sfx.size(), sfx.size(), sfx) != 0) return false;
        const std::size_t dlen = fn.size() - pfx.size() - sfx.size();
        if (dlen < 3u || dlen > 6u) return false;
        uint32_t val = 0u;
        for (std::size_t i = 0; i < dlen; ++i) {
            const char ch = fn[pfx.size() + i];
            if (ch < '0' || ch > '9') return false;
            val = val * 10u + static_cast<uint32_t>(ch - '0');
        }
        if (val == 0u || (val < 1000u ? dlen != 3u : fn[pfx.size()] == '0')) return false;
        out_idx = val;
        return true;
    };
    const char* const kArchivable[] = {"operator_events.jsonl", "ui_events.jsonl", "joint_states.jsonl", "force_d2.jsonl", "weld_process.jsonl"};
    for (std::size_t idx = 0; idx < closed_sessions.size(); ++idx) {
        const auto& s = closed_sessions[idx];
        const bool archive = (idx >= policy.max_hot_sessions) ||
                             ((now_ns > s.started_ns) && ((now_ns - s.started_ns) > policy.hot_max_age_ns));
        if (!archive) continue;
        std::vector<std::string> targets;
        for (const char* fname : kArchivable) targets.emplace_back(fname);
        std::vector<std::pair<uint32_t, std::string>> part_names;
        std::filesystem::directory_iterator dit(s.dir, ec);
        if (ec) return LogStatus::IO_ERROR;
        for (const std::filesystem::directory_iterator dend; dit != dend; dit.increment(ec)) {
            if (ec) return LogStatus::IO_ERROR;
            const auto u8 = dit->path().filename().u8string();
            const std::string fn(u8.begin(), u8.end());
            uint32_t pidx = 0u;
            if (parse_d1_part(fn, pidx)) part_names.emplace_back(pidx, fn);
        }
        if (ec) return LogStatus::IO_ERROR;
        std::sort(part_names.begin(), part_names.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        for (const auto& pn : part_names) targets.push_back(pn.second);
        for (const std::string& fname : targets) {
            bool src_present = false;
            if (!CheckOptionalRegularFile(s.dir / fname, src_present)) return LogStatus::IO_ERROR;
            if (!src_present) continue;
            const auto dst_dir = data_root_ / "cold_archive" / s.session_id;
            std::filesystem::create_directories(dst_dir, ec);
            if (ec || !std::filesystem::is_directory(dst_dir, ec)) return LogStatus::IO_ERROR;
            const auto dst = dst_dir / fname;
            const bool dst_exists = std::filesystem::exists(dst, ec);
            if (ec || dst_exists) return LogStatus::IO_ERROR;
            std::filesystem::rename(s.dir / fname, dst, ec);
            if (ec) return LogStatus::IO_ERROR;
            ++out_report.archived_files;
            if (!AppendJsonLine(data_root_ / "cold_archive" / "retention_manifest.jsonl",
                                nlohmann::json{{"ts_ns", now_ns}, {"session_id", s.session_id},
                                               {"archived_file", fname}, {"safety_logs_untouched", true}})) {
                return LogStatus::IO_ERROR;
            }
        }
    }
    return LogStatus::OK;
}

LogStatus SessionEventLogger::ReadSafetyEventsJsonl(const std::filesystem::path& path,
                                                    std::vector<SafetyEventRecord>& out) {
    return ReadJsonlRows(path, out, [](const nlohmann::json& j, SafetyEventRecord& r) {
        return ReqU64(j, "ts_ns", r.ts_ns) && ReqStr(j, "severity", r.severity) &&
               ReqStr(j, "violation", r.violation) && ReqStr(j, "action", r.action) &&
               OptStr(j, "recovery_hint", r.recovery_hint) && OptStr(j, "correlation_id", r.correlation_id) &&
               OptU16(j, "violation_code", r.violation_code) && OptInt(j, "joint_idx", r.joint_idx, -1) &&
               OptFinite(j, "limit_val", r.limit_val) && OptFinite(j, "actual_val", r.actual_val);
    });
}

LogStatus SessionEventLogger::ReadOperatorEventsJsonl(const std::filesystem::path& path,
                                                      std::vector<OperatorEvent>& out) {
    return ReadJsonlRows(path, out, [](const nlohmann::json& j, OperatorEvent& r) {
        return ReqU64(j, "ts_ns", r.ts_ns) && ReqStr(j, "event", r.event) &&
               OptStr(j, "user_id", r.user_id) && OptStr(j, "job_id", r.job_id) &&
               OptStr(j, "action", r.action) && OptStr(j, "reason", r.reason) &&
               OptStr(j, "correlation_id", r.correlation_id) &&
               OptInt(j, "joint_idx", r.joint_idx, -1) && OptFinite(j, "delta_rad", r.delta_rad);
    });
}

LogStatus SessionEventLogger::ReadUiEventsJsonl(const std::filesystem::path& path,
                                                std::vector<UiEvent>& out) {
    return ReadJsonlRows(path, out, [](const nlohmann::json& j, UiEvent& r) {
        return ReqU64(j, "ts_ns", r.ts_ns) && ReqStr(j, "event", r.event) &&
               OptStr(j, "type", r.type) && OptStr(j, "correlation_id", r.correlation_id) &&
               OptStr(j, "outcome", r.outcome) && OptStr(j, "detail", r.detail);
    });
}

}  // namespace robotcontroller::dataplane
