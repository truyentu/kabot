#include "robotcontroller/dataplane/ForceTorqueLogger.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <limits>
#include <utility>

namespace robotcontroller::dataplane {
namespace {

constexpr double kMaxWrenchVal = 1.0e6;
constexpr std::size_t kMaxD2JsonlLineBytes = 16384u;

double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

bool ValidFrame(const std::string& f) noexcept {
    return f == "tcp" || f == "base" || f == "workpiece" || f == "flange";
}

bool ValidWrench6(const std::array<double, 6>& w) noexcept {
    for (double v : w) {
        if (!std::isfinite(v) || std::fabs(v) > kMaxWrenchVal) return false;
    }
    return true;
}

bool ValidRecord(const ForceTorqueRecord& r) noexcept {
    return r.ts_ns > 0ULL && r.ts_ns <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) &&
           r.status_flags != 0u &&
           (r.status_flags & ~static_cast<uint32_t>(FT_STATUS_MASK)) == 0u &&
           ValidFrame(r.frame) && ValidWrench6(r.wrench_tcp_comp_n_nm) &&
           ValidWrench6(r.wrench_sensor_n_nm);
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
        if (!std::isfinite(v) || std::fabs(v) > kMaxWrenchVal) return false;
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

std::string FormatFtStatusFlags(uint32_t status_flags) {
    if (status_flags == 0u || (status_flags & ~static_cast<uint32_t>(FT_STATUS_MASK)) != 0u) {
        return "INVALID";
    }
    std::string out;
    auto add = [&](uint32_t bit, const char* name) {
        if ((status_flags & bit) != 0u) {
            if (!out.empty()) out.push_back('|');
            out.append(name);
        }
    };
    add(FT_STATUS_VALID, "VALID");
    add(FT_STATUS_SATURATED, "SATURATED");
    add(FT_STATUS_OVERLOAD, "OVERLOAD");
    add(FT_STATUS_TARE_ACTIVE, "TARE_ACTIVE");
    add(FT_STATUS_FAULT, "FAULT");
    return out.empty() ? std::string("INVALID") : out;
}

bool IsFtStatusFaultFlags(uint32_t status_flags) noexcept {
    if ((status_flags & ~static_cast<uint32_t>(FT_STATUS_MASK)) != 0u) return true;
    constexpr uint32_t kFaultBits =
        static_cast<uint32_t>(FT_STATUS_SATURATED | FT_STATUS_OVERLOAD | FT_STATUS_FAULT);
    if ((status_flags & kFaultBits) != 0u) return true;
    return (status_flags & static_cast<uint32_t>(FT_STATUS_VALID)) == 0u;
}

ForceTorqueLogger::ForceTorqueLogger(std::filesystem::path session_dir)
    : session_dir_(std::move(session_dir)) {}

ForceTorqueLogger::~ForceTorqueLogger() noexcept { Close(); }

void ForceTorqueLogger::Close() noexcept {
    try {
        if (stream_.is_open()) {
            stream_.flush();
            stream_.close();
        }
    } catch (...) {}
}

ForceTorqueRecord ForceTorqueLogger::FromAbiFeedback(const FtWrenchFeedbackV1& fb, uint64_t ts_ns,
                                                     const char* frame) {
    ForceTorqueRecord rec{};
    rec.ts_ns = ts_ns;
    rec.seq = fb.seq;
    rec.frame = (frame != nullptr && frame[0] != '\0') ? frame : "tcp";
    const bool hdr_ok = (fb.header.magic == FT_MAGIC_V1 &&
                         fb.header.abi_version == VLA_ABI_VERSION_V1 &&
                         fb.header.struct_size == sizeof(FtWrenchFeedbackV1) &&
                         fb.header.reserved == 0u);
    if (!hdr_ok) {
        rec.status_flags = FT_STATUS_FAULT;
        return rec;
    }
    uint32_t flags = fb.status_flags;
    if (flags == 0u || (flags & ~static_cast<uint32_t>(FT_STATUS_MASK)) != 0u) {
        flags = (flags & static_cast<uint32_t>(FT_STATUS_MASK & ~FT_STATUS_VALID)) |
                static_cast<uint32_t>(FT_STATUS_FAULT);
    }
    bool bad_val = false;
    for (std::size_t i = 0; i < 6u; ++i) {
        const double wt = fb.wrench_tcp_comp_n_nm[i];
        const double ws = fb.wrench_sensor_n_nm[i];
        if (!std::isfinite(wt) || std::fabs(wt) > kMaxWrenchVal) {
            rec.wrench_tcp_comp_n_nm[i] = 0.0;
            bad_val = true;
        } else {
            rec.wrench_tcp_comp_n_nm[i] = CleanZero(wt);
        }
        if (!std::isfinite(ws) || std::fabs(ws) > kMaxWrenchVal) {
            rec.wrench_sensor_n_nm[i] = 0.0;
            bad_val = true;
        } else {
            rec.wrench_sensor_n_nm[i] = CleanZero(ws);
        }
    }
    if (bad_val) {
        flags = (flags & ~static_cast<uint32_t>(FT_STATUS_VALID)) |
                static_cast<uint32_t>(FT_STATUS_FAULT);
    }
    rec.status_flags = flags;
    return rec;
}

LogStatus ForceTorqueLogger::AppendSample(const ForceTorqueRecord& rec) {
    if (session_dir_.empty() || !ValidRecord(rec)) return LogStatus::INVALID_ARGUMENT;
    if (have_record_ && rec.ts_ns < last_ts_ns_) return LogStatus::NON_MONOTONIC_TIMESTAMP;
    if (!stream_.is_open()) {
        std::error_code ec;
        std::filesystem::path check_dir = session_dir_.lexically_normal();
        while (check_dir.has_relative_path() && check_dir.filename().empty()) check_dir = check_dir.parent_path();
        if (check_dir.empty()) return LogStatus::IO_ERROR;
        const auto pre_st = std::filesystem::symlink_status(check_dir, ec);
        if (pre_st.type() == std::filesystem::file_type::not_found) {
            ec.clear();
            std::filesystem::create_directories(check_dir, ec);
            if (ec) return LogStatus::IO_ERROR;
        } else if (ec || pre_st.type() != std::filesystem::file_type::directory) {
            return LogStatus::IO_ERROR;
        }
        const auto dir_st = std::filesystem::symlink_status(check_dir, ec);
        if (ec || dir_st.type() != std::filesystem::file_type::directory) return LogStatus::IO_ERROR;
        const auto path = check_dir / "force_d2.jsonl";
        const auto st = std::filesystem::symlink_status(path, ec);
        if (st.type() != std::filesystem::file_type::not_found &&
            (ec || st.type() != std::filesystem::file_type::regular)) {
            return LogStatus::IO_ERROR;
        }
        stream_.open(path, std::ios::binary | std::ios::app);
        if (!stream_.is_open()) return LogStatus::IO_ERROR;
    }

    std::array<double, 6> tcp_w{}, sen_w{};
    for (std::size_t i = 0; i < 6u; ++i) {
        tcp_w[i] = CleanZero(rec.wrench_tcp_comp_n_nm[i]);
        sen_w[i] = CleanZero(rec.wrench_sensor_n_nm[i]);
    }
    const nlohmann::json line{
        {"schema_version", "ft-wrench-d2/0.1"},
        {"ts_ns", rec.ts_ns},
        {"seq", rec.seq},
        {"frame", rec.frame},
        {"status", FormatFtStatusFlags(rec.status_flags)},
        {"status_flags", rec.status_flags},
        {"wrench_tcp_comp_n_nm", tcp_w},
        {"wrench_sensor_n_nm", sen_w}};
    const std::string dump = line.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    stream_.write(dump.data(), static_cast<std::streamsize>(dump.size()));
    stream_.put('\n');
    stream_.flush();
    if (!stream_.good()) {
        Close();
        return LogStatus::IO_ERROR;
    }

    if (!have_record_) stats_.first_ts_ns = rec.ts_ns;
    stats_.last_ts_ns = rec.ts_ns;
    ++stats_.records_written;
    if (IsFtStatusFaultFlags(rec.status_flags)) ++stats_.fault_records;
    last_ts_ns_ = rec.ts_ns;
    have_record_ = true;
    return LogStatus::OK;
}

LogStatus ForceTorqueLogger::ReadRecordsJsonl(const std::filesystem::path& path,
                                              std::vector<ForceTorqueRecord>& out) {
    try {
        std::error_code ec;
        const auto st = std::filesystem::symlink_status(path, ec);
        if (ec || st.type() != std::filesystem::file_type::regular) return LogStatus::IO_ERROR;
        std::ifstream in(path, std::ios::binary);
        if (!in.is_open()) return LogStatus::IO_ERROR;

        std::vector<ForceTorqueRecord> parsed;
        std::string line, schema, status_str;
        bool oversized = false;
        while (ReadBoundedLine(in, line, kMaxD2JsonlLineBytes, oversized)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty()) continue;
            const auto j = nlohmann::json::parse(line, nullptr, false);
            uint64_t ts = 0, seq64 = 0, sf64 = 0;
            ForceTorqueRecord r{};
            if (j.is_discarded() || !j.is_object() ||
                !ReqStr(j, "schema_version", schema) || schema != "ft-wrench-d2/0.1" ||
                !ReqU64(j, "ts_ns", ts) || ts == 0ULL ||
                ts > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) ||
                !ReqU64(j, "seq", seq64) || seq64 > std::numeric_limits<uint32_t>::max() ||
                !ReqStr(j, "frame", r.frame) || !ValidFrame(r.frame) ||
                !ReqStr(j, "status", status_str) || status_str.empty() ||
                !ReqU64(j, "status_flags", sf64) || sf64 == 0ULL ||
                sf64 > static_cast<uint64_t>(FT_STATUS_MASK) ||
                status_str != FormatFtStatusFlags(static_cast<uint32_t>(sf64)) ||
                !ReqArr6(j, "wrench_tcp_comp_n_nm", r.wrench_tcp_comp_n_nm)) {
                return LogStatus::PARSE_ERROR;
            }
            if (j.contains("wrench_sensor_n_nm") && !ReqArr6(j, "wrench_sensor_n_nm", r.wrench_sensor_n_nm)) {
                return LogStatus::PARSE_ERROR;
            }
            r.ts_ns = ts;
            r.seq = static_cast<uint32_t>(seq64);
            r.status_flags = static_cast<uint32_t>(sf64);
            if (!parsed.empty() && r.ts_ns < parsed.back().ts_ns) return LogStatus::PARSE_ERROR;
            parsed.push_back(std::move(r));
        }
        if (oversized) return LogStatus::PARSE_ERROR;
        if (in.bad()) return LogStatus::IO_ERROR;
        out = std::move(parsed);
        return LogStatus::OK;
    } catch (...) {
        return LogStatus::PARSE_ERROR;
    }
}

}  // namespace robotcontroller::dataplane
