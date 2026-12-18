#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

namespace robotcontroller::dataplane {
namespace {

constexpr double kMaxJointVal = 1.0e6;
constexpr std::size_t kMaxD1JsonlLineBytes = 16384u;

double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

bool ValidArr6(const std::array<double, 6>& a) noexcept {
    for (double v : a) {
        if (!std::isfinite(v) || std::fabs(v) > kMaxJointVal) return false;
    }
    return true;
}

bool ValidArr11(const std::array<double, 11>& a, uint8_t act) noexcept {
    for (std::size_t i = 0; i < 11u; ++i) {
        if (!std::isfinite(a[i]) || std::fabs(a[i]) > kMaxJointVal || (i >= act && a[i] != 0.0)) return false;
    }
    return true;
}

bool ValidRecord(const JointStateRecord& r) noexcept {
    const uint16_t valid_mask = (r.active_joints >= 3u && r.active_joints <= 11u)
                                    ? static_cast<uint16_t>((1u << r.active_joints) - 1u) : 0u;
    return r.ts_ns > 0ULL && r.safety_verdict <= 3u && r.active_joints >= 3u && r.active_joints <= 11u &&
           (r.joint_kind_mask11 & static_cast<uint16_t>(~valid_mask)) == 0u &&
           ValidArr6(r.q_rad) && ValidArr6(r.qd_rad_s) && ValidArr6(r.cmd_q_rad) &&
           ValidArr11(r.q11, r.active_joints) && ValidArr11(r.qd11, r.active_joints) && ValidArr11(r.cmd_q11, r.active_joints);
}

bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_string()) return false;
    out = it->get<std::string>();
    return true;
}

bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { out = it->get<uint64_t>(); return true; }
    const int64_t v = it->get<int64_t>();
    if (v < 0) return false;
    out = static_cast<uint64_t>(v);
    return true;
}

bool ReqArr6(const nlohmann::json& j, const char* k, std::array<double, 6>& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_array() || it->size() != 6u) return false;
    for (std::size_t i = 0; i < 6u; ++i) {
        if (!(*it)[i].is_number()) return false;
        const double v = (*it)[i].get<double>();
        if (!std::isfinite(v) || std::fabs(v) > kMaxJointVal) return false;
        out[i] = CleanZero(v);
    }
    return true;
}

bool ReadBoundedLine(std::istream& in, std::string& out, std::size_t max_bytes, bool& out_oversized) {
    out.clear();
    out_oversized = false;
    char ch = '\0';
    bool got_any = false;
    while (in.get(ch)) {
        got_any = true;
        if (ch == '\n') break;
        if (out.size() >= max_bytes) { out_oversized = true; return false; }
        out.push_back(ch);
    }
    return got_any;
}

}  // namespace

DiskSpaceSample DefaultDiskSpaceProbe(const std::filesystem::path& path) noexcept {
    try {
        if (path.empty()) return {0ULL, 0ULL, false};
        std::error_code ec;
        std::filesystem::path probe_target = std::filesystem::absolute(path, ec);
        if (ec || probe_target.empty()) return {0ULL, 0ULL, false};
        while (!std::filesystem::exists(probe_target, ec)) {
            if (ec) return {0ULL, 0ULL, false};
            const auto parent = probe_target.parent_path();
            if (parent.empty() || parent == probe_target) return {0ULL, 0ULL, false};
            probe_target = parent;
        }
        if (ec) return {0ULL, 0ULL, false};
        const auto sp = std::filesystem::space(probe_target, ec);
        if (ec || sp.capacity == 0ULL || sp.capacity == static_cast<std::uintmax_t>(-1) ||
            sp.available == static_cast<std::uintmax_t>(-1) || sp.available > sp.capacity) {
            return {0ULL, 0ULL, false};
        }
        return {static_cast<uint64_t>(sp.capacity), static_cast<uint64_t>(sp.available), true};
    } catch (...) {
        return {0ULL, 0ULL, false};
    }
}

DiskHealthMonitor::DiskHealthMonitor(std::filesystem::path target_path, DiskGuardConfig cfg,
                                     DiskSpaceProbeFn probe_fn)
    : target_path_(std::move(target_path)),
      cfg_(cfg),
      probe_fn_(probe_fn != nullptr ? probe_fn : DefaultDiskSpaceProbe) {}

bool DiskHealthMonitor::IsConfigValid() const noexcept {
    return !target_path_.empty() &&
           std::isfinite(cfg_.warn_usage_pct) && cfg_.warn_usage_pct > 0.0 && cfg_.warn_usage_pct < 100.0 &&
           std::isfinite(cfg_.shed_d1_usage_pct) && cfg_.shed_d1_usage_pct >= cfg_.warn_usage_pct &&
           cfg_.shed_d1_usage_pct < 100.0 &&
           cfg_.d1_decimation_stride >= 1u && cfg_.probe_every_n_writes >= 1u &&
           cfg_.max_chunk_bytes >= DiskGuardConfig::kMinChunkBytes &&
           cfg_.max_chunk_bytes <= DiskGuardConfig::kMaxChunkBytes;
}

DataPlaneHealthSnapshot DiskHealthMonitor::Evaluate() noexcept {
    snap_.safety_logging_protected = true;
    auto fail_closed = [&]() noexcept {
        snap_.disk_probe_valid = false;
        snap_.disk_capacity_bytes = 0ULL;
        snap_.disk_available_bytes = 0ULL;
        snap_.disk_usage_pct = 0.0;
        snap_.disk_warning_active = true;
        snap_.d1_shedding_active = true;
        try { snap_.disk_alert = "DISK_WARNING"; } catch (...) {}
        return snap_;
    };
    if (!IsConfigValid()) return fail_closed();
    const DiskSpaceSample sample = probe_fn_(target_path_);
    if (!sample.valid || sample.capacity_bytes == 0ULL || sample.available_bytes > sample.capacity_bytes) {
        return fail_closed();
    }
    const double used_pct = std::clamp(
        100.0 * static_cast<double>(sample.capacity_bytes - sample.available_bytes) /
            static_cast<double>(sample.capacity_bytes),
        0.0, 100.0);
    snap_.disk_probe_valid = true;
    snap_.disk_capacity_bytes = sample.capacity_bytes;
    snap_.disk_available_bytes = sample.available_bytes;
    snap_.disk_usage_pct = used_pct;
    snap_.disk_warning_active = (used_pct > cfg_.warn_usage_pct);
    snap_.d1_shedding_active = (used_pct > cfg_.shed_d1_usage_pct);
    try { snap_.disk_alert = snap_.disk_warning_active ? "DISK_WARNING" : "OK"; } catch (...) {}
    return snap_;
}

JointStateLogger::JointStateLogger(std::filesystem::path session_dir, DiskGuardConfig cfg,
                                   DiskSpaceProbeFn probe_fn)
    : session_dir_(session_dir),
      monitor_(std::move(session_dir), cfg, probe_fn) {
    health_.d1_max_chunk_bytes = cfg.max_chunk_bytes;
    health_.d1_compact_encoding = cfg.compact_ndof_encoding;
}

std::filesystem::path JointStateLogger::PartPath(const std::filesystem::path& session_dir, uint32_t part_index) {
    if (part_index == 0u) return session_dir / "joint_states.jsonl";
    std::string num = std::to_string(part_index);
    if (num.size() < 3u) num.insert(0u, 3u - num.size(), '0');
    return session_dir / ("joint_states.part" + num + ".jsonl");
}

JointStateLogger::~JointStateLogger() noexcept { Close(); }

void JointStateLogger::Close() noexcept {
    try {
        if (stream_.is_open()) {
            stream_.flush();
            stream_.close();
        }
    } catch (...) {}
}

DataPlaneHealthSnapshot JointStateLogger::RefreshDiskHealth() noexcept {
    try { if (stream_.is_open()) stream_.flush(); } catch (...) {}
    probed_once_ = true;
    const auto mon = monitor_.Evaluate();
    health_.disk_probe_valid = mon.disk_probe_valid;
    health_.disk_capacity_bytes = mon.disk_capacity_bytes;
    health_.disk_available_bytes = mon.disk_available_bytes;
    health_.disk_usage_pct = mon.disk_usage_pct;
    health_.disk_warning_active = mon.disk_warning_active;
    health_.d1_shedding_active = mon.d1_shedding_active;
    health_.safety_logging_protected = mon.safety_logging_protected;
    try { health_.disk_alert = mon.disk_alert; } catch (...) {}
    return health_;
}

LogStatus JointStateLogger::AppendSample(const JointStateRecord& rec) {
    if (!monitor_.IsConfigValid() || !ValidRecord(rec)) return LogStatus::INVALID_ARGUMENT;
    if (have_record_ && rec.ts_ns < last_ts_ns_) return LogStatus::NON_MONOTONIC_TIMESTAMP;

    const auto& cfg = monitor_.Config();
    const bool decimated = (cfg.d1_decimation_stride > 1u) &&
                           ((seen_samples_ % static_cast<uint64_t>(cfg.d1_decimation_stride)) != 0ULL);
    if (decimated) {
        ++seen_samples_;
        ++health_.d1_records_decimated;
        last_ts_ns_ = rec.ts_ns;
        have_record_ = true;
        return LogStatus::OK;
    }

    if (!probed_once_ || (write_attempts_ % static_cast<uint64_t>(cfg.probe_every_n_writes)) == 0ULL) {
        (void)RefreshDiskHealth();
    }
    ++write_attempts_;

    if (!health_.disk_probe_valid || health_.d1_shedding_active) {
        health_.disk_warning_active = true;
        health_.d1_shedding_active = true;
        health_.disk_alert = "DISK_WARNING";
        ++seen_samples_;
        ++health_.dropped_d1_records;
        last_ts_ns_ = rec.ts_ns;
        have_record_ = true;
        return LogStatus::OK;
    }

    std::array<double, 6> q{}, qd{}, cmd{};
    std::array<double, 11> q11{}, qd11{}, cmd11{};
    bool has11 = false;
    for (std::size_t i = 0; i < 11u; ++i) {
        if (rec.q11[i] != 0.0 || rec.qd11[i] != 0.0 || rec.cmd_q11[i] != 0.0) has11 = true;
    }
    for (std::size_t i = 0; i < 6u; ++i) {
        q[i] = CleanZero(rec.q_rad[i]);
        qd[i] = CleanZero(rec.qd_rad_s[i]);
        cmd[i] = CleanZero(rec.cmd_q_rad[i]);
    }
    for (std::size_t i = 0; i < rec.active_joints && i < 11u; ++i) {
        q11[i] = CleanZero(has11 ? rec.q11[i] : (i < 6u ? rec.q_rad[i] : 0.0));
        qd11[i] = CleanZero(has11 ? rec.qd11[i] : (i < 6u ? rec.qd_rad_s[i] : 0.0));
        cmd11[i] = CleanZero(has11 ? rec.cmd_q11[i] : (i < 6u ? rec.cmd_q_rad[i] : 0.0));
    }
    char line_buf[2560];
    char* p = line_buf;
    char* const end = line_buf + sizeof(line_buf);
    auto put_lit = [&](const char* s) noexcept -> bool {
        const std::size_t len = std::strlen(s);
        if (static_cast<std::size_t>(end - p) < len) return false;
        std::memcpy(p, s, len);
        p += len;
        return true;
    };
    auto put_u64 = [&](uint64_t v) noexcept -> bool {
        const auto r = std::to_chars(p, end, v);
        if (r.ec != std::errc{}) return false;
        p = r.ptr;
        return true;
    };
    auto put_arr = [&](const double* v, std::size_t n) noexcept -> bool {
        if (!put_lit("[")) return false;
        for (std::size_t i = 0; i < n; ++i) {
            if (i > 0u && !put_lit(",")) return false;
            const auto r = std::to_chars(p, end, CleanZero(v[i]));
            if (r.ec != std::errc{}) return false;
            p = r.ptr;
        }
        return put_lit("]");
    };
    const bool omit_dup11 = (rec.active_joints == 6u && rec.joint_kind_mask11 == 0u &&
                             std::equal(q.begin(), q.end(), q11.begin()) &&
                             std::equal(qd.begin(), qd.end(), qd11.begin()) &&
                             std::equal(cmd.begin(), cmd.end(), cmd11.begin()));
    if (cfg.compact_ndof_encoding) {
        const auto act = static_cast<std::size_t>(rec.active_joints);
        if (!put_lit("{\"schema_version\":\"joint-state-d1/0.2\",\"ts_ns\":") || !put_u64(rec.ts_ns) ||
            !put_lit(",\"seq\":") || !put_u64(rec.seq) || !put_lit(",\"active_joints\":") || !put_u64(rec.active_joints) ||
            !put_lit(",\"joint_kind_mask11\":") || !put_u64(rec.joint_kind_mask11) || !put_lit(",\"q\":") || !put_arr(q11.data(), act) ||
            !put_lit(",\"qd\":") || !put_arr(qd11.data(), act) || !put_lit(",\"cmd_q\":") || !put_arr(cmd11.data(), act) ||
            !put_lit(",\"safety_verdict\":") || !put_u64(rec.safety_verdict) || !put_lit(",\"violation_code\":") || !put_u64(rec.violation_code) || !put_lit("}\n"))
            return LogStatus::IO_ERROR;
    } else if (!put_lit("{\"schema_version\":\"joint-state-d1/0.1\",\"ts_ns\":") || !put_u64(rec.ts_ns) ||
        !put_lit(",\"seq\":") || !put_u64(rec.seq) ||
        !put_lit(",\"num_joints\":6,\"active_joints\":") || !put_u64(rec.active_joints) ||
        !put_lit(",\"joint_kind_mask11\":") || !put_u64(rec.joint_kind_mask11) ||
        !put_lit(",\"q\":") || !put_arr(q.data(), 6u) ||
        !put_lit(",\"qd\":") || !put_arr(qd.data(), 6u) ||
        !put_lit(",\"cmd_q\":") || !put_arr(cmd.data(), 6u) ||
        (!omit_dup11 && (!put_lit(",\"q11\":") || !put_arr(q11.data(), 11u) ||
                         !put_lit(",\"qd11\":") || !put_arr(qd11.data(), 11u) ||
                         !put_lit(",\"cmd_q11\":") || !put_arr(cmd11.data(), 11u))) ||
        !put_lit(",\"safety_verdict\":") || !put_u64(rec.safety_verdict) ||
        !put_lit(",\"violation_code\":") || !put_u64(rec.violation_code) || !put_lit("}\n")) {
        return LogStatus::IO_ERROR;
    }
    const auto line_len = static_cast<uint64_t>(p - line_buf);
    if (line_len > cfg.max_chunk_bytes) return LogStatus::INVALID_ARGUMENT;
    if (stream_.is_open() && current_part_bytes_ > 0ULL && (current_part_bytes_ + line_len) > cfg.max_chunk_bytes) {
        stream_.flush(); if (!stream_.good()) { Close(); return LogStatus::IO_ERROR; }
        stream_.close(); if (current_part_index_ >= 999999u) return LogStatus::IO_ERROR;
        ++current_part_index_; current_part_bytes_ = 0ULL;
    }
    if (!stream_.is_open()) {
        std::error_code ec; std::filesystem::create_directories(session_dir_, ec);
        if (ec || !std::filesystem::is_directory(session_dir_, ec)) return LogStatus::IO_ERROR;
        std::filesystem::path target = PartPath(session_dir_, current_part_index_);
        uint64_t existing = 0ULL;
        while (std::filesystem::exists(target, ec) && !ec) {
            const auto sz = std::filesystem::file_size(target, ec);
            if (ec) return LogStatus::IO_ERROR;
            existing = static_cast<uint64_t>(sz);
            const bool has_next = (current_part_index_ < 999999u) && std::filesystem::exists(PartPath(session_dir_, current_part_index_ + 1u), ec);
            if (ec) return LogStatus::IO_ERROR;
            if (!has_next && (existing == 0ULL || (existing + line_len) <= cfg.max_chunk_bytes)) break;
            const std::string fn = target.filename().string();
            if (health_.d1_chunk_files.empty() || health_.d1_chunk_files.back() != fn) health_.d1_chunk_files.push_back(fn);
            if (current_part_index_ >= 999999u) return LogStatus::IO_ERROR;
            ++current_part_index_; existing = 0ULL; target = PartPath(session_dir_, current_part_index_);
        }
        if (ec) return LogStatus::IO_ERROR;
        stream_.open(target, std::ios::binary | std::ios::app);
        if (!stream_.is_open()) return LogStatus::IO_ERROR;
        current_part_bytes_ = existing;
        const std::string fn = target.filename().string();
        if (health_.d1_chunk_files.empty() || health_.d1_chunk_files.back() != fn) health_.d1_chunk_files.push_back(fn);
        health_.d1_chunk_count = static_cast<uint32_t>(health_.d1_chunk_files.size());
    }
    const bool first_in_chunk = (current_part_bytes_ == 0ULL);
    stream_.write(line_buf, static_cast<std::streamsize>(line_len));
    if (first_in_chunk || health_.d1_records_written == 0ULL || rec.safety_verdict != 0u || rec.violation_code != 0u || (health_.d1_records_written & 15ULL) == 15ULL) stream_.flush();
    if (!stream_.good()) {
        Close();
        return LogStatus::IO_ERROR;
    }
    current_part_bytes_ += line_len;

    ++seen_samples_;
    ++health_.d1_records_written;
    health_.last_d1_ts_ns = rec.ts_ns;
    last_ts_ns_ = rec.ts_ns;
    have_record_ = true;
    return LogStatus::OK;
}

LogStatus JointStateLogger::WriteHealthReport(const std::string& session_id) const {
    if (!monitor_.IsConfigValid() || session_id.empty()) return LogStatus::INVALID_ARGUMENT;
    std::error_code ec;
    std::filesystem::create_directories(session_dir_, ec);
    if (ec || !std::filesystem::is_directory(session_dir_, ec)) return LogStatus::IO_ERROR;
    const auto rep_path = HealthReportPath();
    auto tmp_path = rep_path;
    tmp_path += ".tmp";
    if (const bool ex = std::filesystem::exists(rep_path, ec); ec || ex) return LogStatus::IO_ERROR;
    if (const bool ex = std::filesystem::exists(tmp_path, ec); ec || ex) return LogStatus::IO_ERROR;

    const nlohmann::json doc{
        {"schema_version", "dataplane-health/0.1"},
        {"session_id", session_id},
        {"d1_records_written", health_.d1_records_written},
        {"dropped_d1_records", health_.dropped_d1_records},
        {"d1_records_decimated", health_.d1_records_decimated},
        {"last_d1_ts_ns", health_.last_d1_ts_ns},
        {"d1_chunk_count", health_.d1_chunk_count},
        {"d1_chunk_files", health_.d1_chunk_files},
        {"d1_max_chunk_bytes", health_.d1_max_chunk_bytes},
        {"d1_compact_encoding", health_.d1_compact_encoding},
        {"disk_probe_valid", health_.disk_probe_valid},
        {"disk_capacity_bytes", health_.disk_capacity_bytes},
        {"disk_available_bytes", health_.disk_available_bytes},
        {"disk_usage_pct", health_.disk_usage_pct},
        {"disk_alert", health_.disk_warning_active ? "DISK_WARNING" : "OK"},
        {"disk_warning_active", health_.disk_warning_active},
        {"d1_shedding_active", health_.d1_shedding_active},
        {"safety_logging_protected", health_.safety_logging_protected},
        {"missing_streams", nlohmann::json::array({"force_d2", "camera_d4", "imu_d5", "audio_d6"})}};
    {
        std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
        if (!out.is_open()) return LogStatus::IO_ERROR;
        out << doc.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) << '\n';
        out.flush();
        if (!out.good()) return LogStatus::IO_ERROR;
    }
    std::filesystem::rename(tmp_path, rep_path, ec);
    return ec ? LogStatus::IO_ERROR : LogStatus::OK;
}

LogStatus JointStateLogger::ReadRecordsJsonl(const std::filesystem::path& path,
                                             std::vector<JointStateRecord>& out) {
    try {
        std::ifstream in(path, std::ios::binary);
        if (!in.is_open()) return LogStatus::IO_ERROR;
        std::vector<JointStateRecord> parsed;
        std::string line, schema;
        bool oversized = false;
        while (ReadBoundedLine(in, line, kMaxD1JsonlLineBytes, oversized)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty()) continue;
            const auto j = nlohmann::json::parse(line, nullptr, false);
            uint64_t ts = 0, seq64 = 0, nj = 0, verd = 0, vcode = 0;
            JointStateRecord rec{};
            if (j.is_discarded() || !j.is_object() || !ReqStr(j, "schema_version", schema) ||
                (schema != "joint-state-d1/0.1" && schema != "joint-state-d1/0.2") ||
                !ReqU64(j, "ts_ns", ts) || ts == 0ULL ||
                !ReqU64(j, "seq", seq64) || seq64 > std::numeric_limits<uint32_t>::max() ||
                !ReqU64(j, "safety_verdict", verd) || verd > 3ULL ||
                !ReqU64(j, "violation_code", vcode) || vcode > std::numeric_limits<uint16_t>::max()) {
                return LogStatus::PARSE_ERROR;
            }
            if (!parsed.empty() && ts < parsed.back().ts_ns) return LogStatus::PARSE_ERROR;
            rec.ts_ns = ts;
            rec.seq = static_cast<uint32_t>(seq64);
            rec.safety_verdict = static_cast<uint8_t>(verd);
            rec.violation_code = static_cast<uint16_t>(vcode);
            if (schema == "joint-state-d1/0.2") {
                uint64_t act64 = 0ULL, mask64 = 0ULL;
                if (j.contains("num_joints") || j.contains("q11") || j.contains("qd11") || j.contains("cmd_q11") ||
                    !ReqU64(j, "active_joints", act64) || act64 < 3ULL || act64 > 11ULL ||
                    !ReqU64(j, "joint_kind_mask11", mask64) || mask64 >= (1ULL << act64)) return LogStatus::PARSE_ERROR;
                rec.active_joints = static_cast<uint8_t>(act64); rec.joint_kind_mask11 = static_cast<uint16_t>(mask64);
                auto req_n = [&](const char* k, std::array<double, 11>& dst11, std::array<double, 6>& dst6) {
                    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != act64) return false;
                    for (std::size_t i = 0; i < act64; ++i) {
                        if (!(*it)[i].is_number()) return false;
                        const double v = CleanZero((*it)[i].get<double>());
                        if (!std::isfinite(v) || std::fabs(v) > kMaxJointVal) return false;
                        dst11[i] = v; if (i < 6u) dst6[i] = v;
                    }
                    return true;
                };
                if (!req_n("q", rec.q11, rec.q_rad) || !req_n("qd", rec.qd11, rec.qd_rad_s) || !req_n("cmd_q", rec.cmd_q11, rec.cmd_q_rad)) return LogStatus::PARSE_ERROR;
                parsed.push_back(rec);
                continue;
            }
            if (!ReqU64(j, "num_joints", nj) || nj != 6ULL ||
                !ReqArr6(j, "q", rec.q_rad) || !ReqArr6(j, "qd", rec.qd_rad_s) || !ReqArr6(j, "cmd_q", rec.cmd_q_rad)) return LogStatus::PARSE_ERROR;
            uint64_t act64 = 6ULL, mask64 = 0ULL;
            if (j.contains("active_joints") && (!ReqU64(j, "active_joints", act64) || act64 < 3ULL || act64 > 11ULL)) return LogStatus::PARSE_ERROR;
            if (j.contains("joint_kind_mask11") && (!ReqU64(j, "joint_kind_mask11", mask64) || mask64 >= (1ULL << act64))) return LogStatus::PARSE_ERROR;
            rec.active_joints = static_cast<uint8_t>(act64);
            rec.joint_kind_mask11 = static_cast<uint16_t>(mask64);
            for (std::size_t i = 0; i < 6u && i < rec.active_joints; ++i) {
                rec.q11[i] = rec.q_rad[i]; rec.qd11[i] = rec.qd_rad_s[i]; rec.cmd_q11[i] = rec.cmd_q_rad[i];
            }
            auto opt11 = [&](const char* k, std::array<double, 11>& dst) {
                const auto it = j.find(k); if (it == j.end()) return true;
                if (!it->is_array() || it->size() != 11u) return false;
                for (std::size_t i = 0; i < 11u; ++i) {
                    if (!(*it)[i].is_number()) return false;
                    const double v = CleanZero((*it)[i].get<double>());
                    if (!std::isfinite(v) || std::fabs(v) > kMaxJointVal || (i >= rec.active_joints && v != 0.0)) return false;
                    dst[i] = v;
                }
                return true;
            };
            if (!opt11("q11", rec.q11) || !opt11("qd11", rec.qd11) || !opt11("cmd_q11", rec.cmd_q11)) return LogStatus::PARSE_ERROR;
            parsed.push_back(rec);
        }
        if (oversized) return LogStatus::PARSE_ERROR;
        if (in.bad()) return LogStatus::IO_ERROR;
        out = std::move(parsed);
        return LogStatus::OK;
    } catch (...) {
        return LogStatus::PARSE_ERROR;
    }
}

LogStatus JointStateLogger::ReadSessionRecordsJsonl(const std::filesystem::path& session_dir, std::vector<JointStateRecord>& out) {
    try {
        std::error_code ec;
        if (session_dir.empty() || !std::filesystem::is_directory(session_dir, ec) || ec) return LogStatus::IO_ERROR;
        std::vector<uint32_t> extra;
        const std::string pfx = "joint_states.part", sfx = ".jsonl";
        std::filesystem::directory_iterator dit(session_dir, ec), dend;
        if (ec) return LogStatus::IO_ERROR;
        for (; dit != dend; dit.increment(ec)) {
            if (ec) return LogStatus::IO_ERROR;
            const std::string fn = dit->path().filename().string();
            if (fn.size() < pfx.size() + sfx.size() || fn.compare(0u, pfx.size(), pfx) != 0 || fn.compare(fn.size() - sfx.size(), sfx.size(), sfx) != 0) continue;
            const std::string num = fn.substr(pfx.size(), fn.size() - pfx.size() - sfx.size());
            uint32_t idx = 0u; const auto r = std::from_chars(num.data(), num.data() + num.size(), idx);
            if (r.ec != std::errc{} || r.ptr != num.data() + num.size() || idx == 0u || PartPath(session_dir, idx).filename().string() != fn) return LogStatus::PARSE_ERROR;
            extra.push_back(idx);
        }
        std::sort(extra.begin(), extra.end());
        for (std::size_t i = 0; i < extra.size(); ++i) if (extra[i] != static_cast<uint32_t>(i + 1u)) return LogStatus::PARSE_ERROR;
        const auto p0 = PartPath(session_dir, 0u);
        if (!std::filesystem::exists(p0, ec) || ec) return extra.empty() ? LogStatus::IO_ERROR : LogStatus::PARSE_ERROR;
        std::vector<JointStateRecord> all;
        if (const auto st0 = ReadRecordsJsonl(p0, all); st0 != LogStatus::OK) return st0;
        for (uint32_t k : extra) {
            std::vector<JointStateRecord> chunk;
            if (const auto stk = ReadRecordsJsonl(PartPath(session_dir, k), chunk); stk != LogStatus::OK) return stk;
            if (!all.empty() && !chunk.empty() && chunk.front().ts_ns < all.back().ts_ns) return LogStatus::PARSE_ERROR;
            all.insert(all.end(), chunk.begin(), chunk.end());
        }
        out = std::move(all); return LogStatus::OK;
    } catch (...) { return LogStatus::PARSE_ERROR; }
}

}  // namespace robotcontroller::dataplane
