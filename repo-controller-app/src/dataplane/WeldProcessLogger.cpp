#include "robotcontroller/dataplane/WeldProcessLogger.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <fstream>
#include <limits>

namespace robotcontroller::dataplane {
namespace {
bool ValidRec(const WeldProcessRecord& r) noexcept {
    return static_cast<unsigned>(r.state) < 7u && static_cast<unsigned>(r.fault_code) < 9u &&
           std::isfinite(r.requested_wire_feed_mm_min) && std::isfinite(r.measured_wire_feed_mm_min) &&
           std::isfinite(r.requested_voltage_v) && std::isfinite(r.measured_voltage_v) &&
           std::isfinite(r.requested_current_a) && std::isfinite(r.measured_current_a) &&
           std::isfinite(r.requested_travel_speed_mm_s) && r.requested_travel_speed_mm_s >= 0.0 &&
           std::isfinite(r.weave_amplitude_mm) && r.weave_amplitude_mm >= 0.0;
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_string()) return false;
    out = it->get<std::string>(); return true;
}
bool ParseState(const std::string& s, welding::WeldState& out) noexcept {
    for (uint8_t i = 0; i < 7u; ++i) if (s == welding::ToString(static_cast<welding::WeldState>(i))) { out = static_cast<welding::WeldState>(i); return true; }
    return false;
}
bool ParseFault(const std::string& s, welding::WeldFaultCode& out) noexcept {
    for (uint8_t i = 0; i < 9u; ++i) if (s == welding::ToString(static_cast<welding::WeldFaultCode>(i))) { out = static_cast<welding::WeldFaultCode>(i); return true; }
    return false;
}
bool ReadNum(const nlohmann::json& j, const char* k, double& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number()) return false;
    out = it->get<double>(); return std::isfinite(out);
}
}  // namespace

WeldProcessLogger::WeldProcessLogger(std::filesystem::path session_dir) : session_dir_(std::move(session_dir)) {}
WeldProcessLogger::~WeldProcessLogger() noexcept { Close(); }

void WeldProcessLogger::Close() noexcept {
    try {
        if (stream_.is_open()) {
            stream_.flush();
            stream_.close();
        }
    } catch (...) {}
}

LogStatus WeldProcessLogger::AppendRecord(const WeldProcessRecord& rec, uint64_t cycle_ns) {
    if (session_dir_.empty() || cycle_ns == 0ULL || !ValidRec(rec)) return LogStatus::INVALID_ARGUMENT;
    const double dt_s = static_cast<double>(cycle_ns) * 1e-9;
    const double next_len = stats_.estimated_weld_length_m + ((rec.arc_on && !rec.dry_run) ? (rec.requested_travel_speed_mm_s * 1e-3 * dt_s) : 0.0);
    if (!std::isfinite(next_len)) return LogStatus::INVALID_ARGUMENT;
    const uint64_t ts = (rec.ts_ns == 0ULL) ? DefaultMonotonicNowNs() : rec.ts_ns;
    if (have_record_ && ts < last_ts_ns_) return LogStatus::NON_MONOTONIC_TIMESTAMP;
    if (!stream_.is_open()) {
        std::error_code ec; std::filesystem::create_directories(session_dir_, ec);
        if (ec || !std::filesystem::is_directory(session_dir_, ec)) return LogStatus::IO_ERROR;
        stream_.open(JsonlPath(), std::ios::binary | std::ios::app);
        if (!stream_.is_open()) return LogStatus::IO_ERROR;
    }
    const nlohmann::json line{
        {"schema_version", "weld-d3/0.1"}, {"ts_ns", ts}, {"seq", rec.seq}, {"state", welding::ToString(rec.state)},
        {"fault_code", welding::ToString(rec.fault_code)}, {"arc_on", rec.arc_on}, {"gas_valve_on", rec.gas_valve_on},
        {"weave_active", rec.weave_active}, {"dry_run", rec.dry_run}, {"weave_amplitude_mm", rec.weave_amplitude_mm},
        {"requested", {{"wire_feed_mm_min", rec.requested_wire_feed_mm_min}, {"voltage_v", rec.requested_voltage_v},
                       {"current_a", rec.requested_current_a}, {"travel_speed_mm_s", rec.requested_travel_speed_mm_s}}},
        {"measured", {{"wire_feed_mm_min", rec.measured_wire_feed_mm_min}, {"voltage_v", rec.measured_voltage_v}, {"current_a", rec.measured_current_a}}}};
    const std::string dump = line.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    stream_.write(dump.data(), static_cast<std::streamsize>(dump.size()));
    stream_.put('\n');
    stream_.flush();
    if (!stream_.good()) { Close(); return LogStatus::IO_ERROR; }
    if (!have_record_) stats_.started_ts_ns = ts;
    stats_.ended_ts_ns = ts; last_ts_ns_ = ts; ++stats_.records_logged;
    if (rec.arc_on && !rec.dry_run) { ++stats_.arc_on_cycles; stats_.arc_on_time_s += dt_s; stats_.estimated_weld_length_m = next_len; }
    if (rec.state == welding::WeldState::FAULT_LATCHED && (!have_record_ || prev_state_ != welding::WeldState::FAULT_LATCHED)) ++stats_.fault_aborts;
    prev_state_ = rec.state; have_record_ = true; return LogStatus::OK;
}

LogStatus WeldProcessLogger::WriteSessionReport(const std::string& session_id, const std::string& recipe_id,
                                                const std::string& job_id, const std::string& provenance_hash) const {
    if (session_dir_.empty() || session_id.empty()) return LogStatus::INVALID_ARGUMENT;
    std::error_code ec; std::filesystem::create_directories(session_dir_, ec);
    if (ec || !std::filesystem::is_directory(session_dir_, ec)) return LogStatus::IO_ERROR;
    const auto rep_path = ReportPath(); auto tmp_path = rep_path; tmp_path += ".tmp";
    if (const bool ex = std::filesystem::exists(rep_path, ec); ec || ex) return LogStatus::IO_ERROR;
    if (const bool ex = std::filesystem::exists(tmp_path, ec); ec || ex) return LogStatus::IO_ERROR;
    const nlohmann::json doc{
        {"schema_version", "weld-session-report/0.1"}, {"session_id", session_id}, {"recipe_id", recipe_id}, {"job_id", job_id},
        {"provenance_hash", provenance_hash}, {"started_ts_ns", stats_.started_ts_ns}, {"ended_ts_ns", stats_.ended_ts_ns},
        {"records_logged", stats_.records_logged}, {"arc_on_cycles", stats_.arc_on_cycles}, {"fault_aborts", stats_.fault_aborts},
        {"arc_on_time_s", stats_.arc_on_time_s}, {"estimated_weld_length_m", stats_.estimated_weld_length_m}, {"missing_streams", stats_.missing_streams}};
    { std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc); if (!out.is_open()) return LogStatus::IO_ERROR;
      out << doc.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) << '\n'; out.flush(); if (!out.good()) return LogStatus::IO_ERROR; }
    std::filesystem::rename(tmp_path, rep_path, ec);
    return ec ? LogStatus::IO_ERROR : LogStatus::OK;
}

LogStatus WeldProcessLogger::ReadRecordsJsonl(const std::filesystem::path& path, std::vector<WeldProcessRecord>& out) {
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) return LogStatus::IO_ERROR;
    std::vector<WeldProcessRecord> parsed; std::string line, schema, st_str, fc_str;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        const auto j = nlohmann::json::parse(line, nullptr, false);
        if (!j.is_object() || !ReqStr(j, "schema_version", schema) || schema != "weld-d3/0.1" ||
            !ReqStr(j, "state", st_str) || !ReqStr(j, "fault_code", fc_str) ||
            !j.contains("ts_ns") || !j["ts_ns"].is_number_unsigned() || !j.contains("seq") || !j["seq"].is_number_unsigned() ||
            !j.contains("arc_on") || !j["arc_on"].is_boolean() || !j.contains("gas_valve_on") || !j["gas_valve_on"].is_boolean() ||
            !j.contains("weave_active") || !j["weave_active"].is_boolean() || !j.contains("dry_run") || !j["dry_run"].is_boolean() ||
            !j.contains("requested") || !j["requested"].is_object() || !j.contains("measured") || !j["measured"].is_object()) return LogStatus::PARSE_ERROR;
        const uint64_t seq64 = j["seq"].get<uint64_t>();
        if (seq64 > std::numeric_limits<uint32_t>::max()) return LogStatus::PARSE_ERROR;
        WeldProcessRecord r{j["ts_ns"].get<uint64_t>(), static_cast<uint32_t>(seq64), welding::WeldState::IDLE, welding::WeldFaultCode::NONE,
                            j["arc_on"].get<bool>(), j["gas_valve_on"].get<bool>(), j["weave_active"].get<bool>(), j["dry_run"].get<bool>()};
        if ((!parsed.empty() && r.ts_ns < parsed.back().ts_ns) || !ParseState(st_str, r.state) || !ParseFault(fc_str, r.fault_code) ||
            !ReadNum(j, "weave_amplitude_mm", r.weave_amplitude_mm) || r.weave_amplitude_mm < 0.0 ||
            !ReadNum(j["requested"], "wire_feed_mm_min", r.requested_wire_feed_mm_min) || !ReadNum(j["requested"], "voltage_v", r.requested_voltage_v) ||
            !ReadNum(j["requested"], "current_a", r.requested_current_a) || !ReadNum(j["requested"], "travel_speed_mm_s", r.requested_travel_speed_mm_s) ||
            r.requested_travel_speed_mm_s < 0.0 || !ReadNum(j["measured"], "wire_feed_mm_min", r.measured_wire_feed_mm_min) ||
            !ReadNum(j["measured"], "voltage_v", r.measured_voltage_v) || !ReadNum(j["measured"], "current_a", r.measured_current_a)) return LogStatus::PARSE_ERROR;
        parsed.push_back(r);
    }
    if (in.bad()) return LogStatus::IO_ERROR;
    out = std::move(parsed); return LogStatus::OK;
}
}  // namespace robotcontroller::dataplane
