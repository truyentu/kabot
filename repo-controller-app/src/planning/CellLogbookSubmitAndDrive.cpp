#include "robotcontroller/planning/CellLogbookSubmitAndDrive.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <fstream>

namespace robotcontroller::planning {
namespace {
constexpr std::size_t kMinLogCap = 4, kMaxLogCap = 65536, kMaxSubmitRules = 64;
constexpr int64_t kMaxFormatEpochMs = 253402300799999LL;  // 9999-12-31 23:59:59'999

bool IsSafeAsciiToken(const std::string& s, std::size_t max_len = 64) noexcept {
    if (s.empty() || s.size() > max_len) return false;
    for (unsigned char c : s) if (!(std::isalnum(c) || c == '_' || c == '-' || c == '.')) return false;
    return true;
}
bool IsValidUtf8NoNulStr(const std::string& s, std::size_t max_len = 512) noexcept {
    if (s.empty() || s.size() > max_len) return false;
    for (std::size_t i = 0; i < s.size();) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        if (c == 0u) return false;
        if (c < 0x80u) { ++i; continue; }
        std::size_t len = (c >= 0xC2u && c <= 0xDFu) ? 2u : ((c >= 0xE0u && c <= 0xEFu) ? 3u : ((c >= 0xF0u && c <= 0xF4u) ? 4u : 0u));
        if (len == 0u || i + len > s.size()) return false;
        const unsigned char c1 = static_cast<unsigned char>(s[i + 1u]);
        if ((c == 0xE0u && c1 < 0xA0u) || (c == 0xEDu && c1 >= 0xA0u) || (c == 0xF0u && c1 < 0x90u) || (c == 0xF4u && c1 >= 0x90u)) return false;
        for (std::size_t k = 1u; k < len; ++k) if ((static_cast<unsigned char>(s[i + k]) & 0xC0u) != 0x80u) return false;
        i += len;
    }
    return true;
}
bool ContainsWord(const std::string& up, const char* kw) noexcept {
    const std::string w(kw);
    for (std::size_t pos = 0; (pos = up.find(w, pos)) != std::string::npos;) {
        const bool l_ok = (pos == 0u) || !(std::isalnum(static_cast<unsigned char>(up[pos - 1u])) || up[pos - 1u] == '_' || up[pos - 1u] == '$');
        const std::size_t end = pos + w.size();
        const bool r_ok = (end >= up.size()) || !(std::isalnum(static_cast<unsigned char>(up[end])) || up[end] == '_');
        if (l_ok && r_ok) return true;
        pos = end;
    }
    return false;
}
bool HasForbiddenMotionOrSafetyWrite(const std::string& raw) noexcept {
    if (raw.size() > 256u) return true;
    std::string up; up.reserve(raw.size());
    for (unsigned char c : raw) {
        if (c == 0u || (c < 0x20u && c != '\t')) return true;
        up.push_back(static_cast<char>(std::toupper(c)));
    }
    static const char* const kMotionKw[] = {
        "PTP", "PTP_REL", "LIN", "LIN_REL", "CIRC", "CIRC_REL", "SPL", "SPTP", "SLIN", "SCIRC",
        "SPLINE", "ASYPTP", "BRAKE", "TRIGGER", "HOME", "JOG", "PULSE", "ANOUT", "HALT", "WAIT"
    };
    for (const char* kw : kMotionKw) if (ContainsWord(up, kw)) return true;
    static const char* const kSysVars[] = {
        "$VEL", "$ACC", "$OV_PRO", "$OV_JOG", "$POS_ACT", "$AXIS_ACT", "$TOOL", "$BASE", "$LOAD", "$TORQUE", "$EX_AX"
    };
    for (const char* sv : kSysVars) if (up.find(sv) != std::string::npos) return true;
    for (std::size_t i = 0; i < up.size(); ++i) {
        if (up[i] == '=' && (i == 0u || (up[i - 1u] != '=' && up[i - 1u] != '!' && up[i - 1u] != '<' && up[i - 1u] != '>')) &&
            (i + 1u >= up.size() || up[i + 1u] != '=')) {
            const std::string lhs = up.substr(0, i);
            static const char* const kRoInputs[] = {
                "$IN[", "$MOVE_ENABLE", "$DRIVES_OFF", "$DRIVES_ON", "$USER_SAF", "$ALARM_STOP",
                "$SAFETY", "$SAFE", "$IMM_STOP", "$PERI_RDY", "$STOPMESS", "$PRO_ACT", "$MODE_OP", "$ROB_STOP"
            };
            for (const char* ro : kRoInputs) if (lhs.find(ro) != std::string::npos) return true;
        }
    }
    return false;
}
uint16_t EncodeStatusword(Cia402State st, bool dc_bus_ready) noexcept {
    uint16_t sw = 0x0000u;
    switch (st) {
        case Cia402State::NOT_READY_TO_SWITCH_ON: sw = 0x0000u; break;
        case Cia402State::SWITCH_ON_DISABLED:     sw = 0x0040u; break;
        case Cia402State::READY_TO_SWITCH_ON:     sw = 0x0021u; break;
        case Cia402State::SWITCHED_ON:            sw = 0x0023u; break;
        case Cia402State::OPERATION_ENABLED:      sw = 0x0027u; break;
        case Cia402State::QUICK_STOP_ACTIVE:      sw = 0x0007u; break;
        case Cia402State::FAULT_REACTION_ACTIVE:  sw = 0x000Fu; break;
        case Cia402State::FAULT:                  sw = 0x0008u; break;
    }
    return (dc_bus_ready && st != Cia402State::NOT_READY_TO_SWITCH_ON) ? static_cast<uint16_t>(sw | 0x0010u) : sw;
}
}  // namespace

const char* ToString(LogbookStatus st) noexcept {
    static const char* const k[] = {"OK", "INVALID_ARGUMENT", "IO_ERROR", "CORRUPT_LOGBOOK", "BUFFER_FULL_PROTECTED"};
    return static_cast<unsigned>(st) < 5u ? k[static_cast<unsigned>(st)] : "INVALID_ARGUMENT";
}
const char* ToString(LogbookMessageType tp) noexcept {
    static const char* const k[] = {"STATUS", "NOTIFICATION", "ACKNOWLEDGEMENT", "WAIT", "DIALOG", "ERROR_MSG"};
    return static_cast<unsigned>(tp) < 6u ? k[static_cast<unsigned>(tp)] : "STATUS";
}
const char* ToString(LogbookUserClass cls) noexcept {
    static const char* const k[] = {"USER", "EXPERT", "INTERNAL"};
    return static_cast<unsigned>(cls) < 3u ? k[static_cast<unsigned>(cls)] : "USER";
}
const char* ToString(SubmitStatus st) noexcept {
    static const char* const k[] = {"OK", "INVALID_ARGUMENT", "FORBIDDEN_MOTION_OR_SAFETY_WRITE", "MAX_RULES_EXCEEDED", "OUTPUT_CONFLICT", "NOT_RUNNING"};
    return static_cast<unsigned>(st) < 6u ? k[static_cast<unsigned>(st)] : "INVALID_ARGUMENT";
}
const char* ToString(SubmitTaskState st) noexcept {
    static const char* const k[] = {"DESELECTED", "RUNNING", "STOPPED", "ERROR_STATE"};
    return static_cast<unsigned>(st) < 4u ? k[static_cast<unsigned>(st)] : "DESELECTED";
}
const char* ToString(SubmitStopMode m) noexcept {
    static const char* const k[] = {"NONE", "RAMP_DOWN", "PATH_MAINTAINING"};
    return static_cast<unsigned>(m) < 3u ? k[static_cast<unsigned>(m)] : "NONE";
}
const char* ToString(Cia402State st) noexcept {
    static const char* const k[] = {
        "NOT_READY_TO_SWITCH_ON", "SWITCH_ON_DISABLED", "READY_TO_SWITCH_ON", "SWITCHED_ON",
        "OPERATION_ENABLED", "QUICK_STOP_ACTIVE", "FAULT_REACTION_ACTIVE", "FAULT"
    };
    return static_cast<unsigned>(st) < 8u ? k[static_cast<unsigned>(st)] : "FAULT";
}

std::string FormatKssTimestampMs(int64_t epoch_ms) {
    const int64_t clamped_ms = std::clamp(epoch_ms, 0LL, kMaxFormatEpochMs);
    const int64_t total_s = clamped_ms / 1000LL, days = total_s / 86400LL, rem_s = total_s % 86400LL;
    const int ms = static_cast<int>(clamped_ms % 1000LL);
    const int hh = static_cast<int>(rem_s / 3600LL), mm = static_cast<int>((rem_s % 3600LL) / 60LL), ss = static_cast<int>(rem_s % 60LL);
    const int64_t z = days + 719468LL, era = (z >= 0 ? z : z - 146096LL) / 146097LL;
    const uint64_t doe = static_cast<uint64_t>(z - era * 146097LL);
    const uint64_t yoe = (doe - doe / 1460ULL + doe / 36524ULL - doe / 146096ULL) / 365ULL;
    int64_t y = static_cast<int64_t>(yoe) + era * 400LL;
    const uint64_t doy = doe - (365ULL * yoe + yoe / 4ULL - yoe / 100ULL), mp = (5ULL * doy + 2ULL) / 153ULL;
    const int d = static_cast<int>(doy - (153ULL * mp + 2ULL) / 5ULL + 1ULL), m = static_cast<int>(mp < 10ULL ? mp + 3ULL : mp - 9ULL);
    if (m <= 2) ++y;
    char buf[32]{};
    std::snprintf(buf, sizeof(buf), "%04lld-%02d-%02d %02d:%02d:%02d'%03d", static_cast<long long>(y), m, d, hh, mm, ss, ms);
    return std::string(buf);
}

bool LogbookFilter6x3::IsAllowed(LogbookMessageType tp, LogbookUserClass cls) const noexcept {
    const unsigned ti = static_cast<unsigned>(tp), ci = static_cast<unsigned>(cls);
    return ti < 6u && ci < 3u && ((enabled_mask & (1u << (ti * 3u + ci))) != 0u);
}
void LogbookFilter6x3::SetAllowed(LogbookMessageType tp, LogbookUserClass cls, bool allow) noexcept {
    const unsigned ti = static_cast<unsigned>(tp), ci = static_cast<unsigned>(cls);
    if (ti >= 6u || ci >= 3u) return;
    const uint32_t bit = (1u << (ti * 3u + ci));
    enabled_mask = allow ? ((enabled_mask | bit) & 0x3FFFFu) : (enabled_mask & ~bit & 0x3FFFFu);
}

StructuredLogbookEngine::StructuredLogbookEngine(std::size_t max_capacity)
    : max_capacity_(std::clamp(max_capacity, kMinLogCap, kMaxLogCap)) {}

LogbookStatus StructuredLogbookEngine::ConfigureCapacity(std::size_t max_capacity) {
    if (max_capacity < kMinLogCap || max_capacity > kMaxLogCap) return LogbookStatus::INVALID_ARGUMENT;
    if (ProtectedCount() > max_capacity) return LogbookStatus::BUFFER_FULL_PROTECTED;
    while (entries_.size() > max_capacity) {
        const auto it = std::find_if(entries_.begin(), entries_.end(), [](const LogbookEntry& e) {
            return !e.safety_protected && e.type != LogbookMessageType::ERROR_MSG;
        });
        if (it == entries_.end()) return LogbookStatus::BUFFER_FULL_PROTECTED;
        entries_.erase(it); ++evicted_non_error_;
    }
    max_capacity_ = max_capacity; ++revision_;
    return LogbookStatus::OK;
}

std::size_t StructuredLogbookEngine::ProtectedCount() const noexcept {
    return static_cast<std::size_t>(std::count_if(entries_.begin(), entries_.end(), [](const LogbookEntry& e) {
        return e.safety_protected || e.type == LogbookMessageType::ERROR_MSG;
    }));
}

LogbookStatus StructuredLogbookEngine::Append(
    int64_t epoch_ms, LogbookMessageType type, LogbookUserClass user_class,
    const std::string& code, const std::string& module_name, const std::string& message,
    bool safety_protected, uint64_t* out_seq) {
    if (epoch_ms < 0 || epoch_ms > kMaxFormatEpochMs || static_cast<unsigned>(type) >= 6u ||
        static_cast<unsigned>(user_class) >= 3u || !IsSafeAsciiToken(code, 64) ||
        !IsSafeAsciiToken(module_name, 64) || !IsValidUtf8NoNulStr(message, 512))
        return LogbookStatus::INVALID_ARGUMENT;
    if (entries_.size() >= max_capacity_) {
        const auto it = std::find_if(entries_.begin(), entries_.end(), [](const LogbookEntry& e) {
            return !e.safety_protected && e.type != LogbookMessageType::ERROR_MSG;
        });
        if (it == entries_.end()) { ++overrun_rejected_; return LogbookStatus::BUFFER_FULL_PROTECTED; }
        entries_.erase(it); ++evicted_non_error_;
    }
    const bool prot = safety_protected || (type == LogbookMessageType::ERROR_MSG);
    const uint64_t sq = next_seq_++;
    entries_.push_back({sq, epoch_ms, FormatKssTimestampMs(epoch_ms), code, module_name, message, type, user_class, prot});
    ++revision_;
    if (out_seq != nullptr) *out_seq = sq;
    return LogbookStatus::OK;
}

std::vector<LogbookEntry> StructuredLogbookEngine::Query(const LogbookFilter6x3* custom_filter, std::size_t max_results) const {
    if (max_results == 0u) return {};
    const LogbookFilter6x3 f = (custom_filter != nullptr) ? *custom_filter : filter_;
    std::vector<LogbookEntry> matched;
    matched.reserve(std::min(entries_.size(), max_results));
    for (const auto& e : entries_) if (f.IsAllowed(e.type, e.user_class)) matched.push_back(e);
    if (matched.size() > max_results) matched.erase(matched.begin(), matched.end() - static_cast<std::ptrdiff_t>(max_results));
    return matched;
}

LogbookStatus StructuredLogbookEngine::SaveToDisk(const std::filesystem::path& file_path) const {
    if (file_path.empty() || file_path.filename().empty()) return LogbookStatus::INVALID_ARGUMENT;
    std::error_code ec;
    if (const auto p = file_path.parent_path(); !p.empty()) {
        std::filesystem::create_directories(p, ec);
        if (ec || !std::filesystem::is_directory(p, ec)) return LogbookStatus::IO_ERROR;
    }
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& e : entries_) arr.push_back({
        {"seq", e.seq}, {"epoch_ms", e.epoch_ms}, {"kss_timestamp", e.kss_timestamp}, {"code", e.code},
        {"module_name", e.module_name}, {"message", e.message}, {"type", static_cast<uint8_t>(e.type)},
        {"user_class", static_cast<uint8_t>(e.user_class)}, {"safety_protected", e.safety_protected}});
    const std::string body = nlohmann::json{
        {"schema_version", "kss-logbook/1.0"}, {"max_capacity", max_capacity_},
        {"filter_mask", filter_.enabled_mask & 0x3FFFFu}, {"next_seq", next_seq_},
        {"evicted_non_error", evicted_non_error_}, {"overrun_rejected", overrun_rejected_},
        {"revision", revision_}, {"entries", std::move(arr)}}.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    auto tmp = file_path; tmp += ".tmp." + std::to_string(revision_);
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out.is_open()) return LogbookStatus::IO_ERROR;
        out << body << '\n'; out.flush();
        if (!out.good()) return LogbookStatus::IO_ERROR;
    }
    std::filesystem::rename(tmp, file_path, ec);
    return ec ? LogbookStatus::IO_ERROR : LogbookStatus::OK;
}

LogbookStatus StructuredLogbookEngine::LoadFromDisk(const std::filesystem::path& file_path) {
    if (file_path.empty()) return LogbookStatus::INVALID_ARGUMENT;
    std::ifstream in(file_path, std::ios::binary);
    if (!in.is_open()) return LogbookStatus::IO_ERROR;
    const std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (raw.empty() || raw.size() > 8388608u) return LogbookStatus::CORRUPT_LOGBOOK;
    const auto j = nlohmann::json::parse(raw, nullptr, false);
    if (j.is_discarded() || !j.is_object() || j.value("schema_version", "") != "kss-logbook/1.0" ||
        !j.contains("max_capacity") || !j["max_capacity"].is_number_unsigned() ||
        !j.contains("filter_mask") || !j["filter_mask"].is_number_unsigned() ||
        !j.contains("next_seq") || !j["next_seq"].is_number_unsigned() ||
        !j.contains("evicted_non_error") || !j["evicted_non_error"].is_number_unsigned() ||
        !j.contains("overrun_rejected") || !j["overrun_rejected"].is_number_unsigned() ||
        !j.contains("revision") || !j["revision"].is_number_unsigned() ||
        !j.contains("entries") || !j["entries"].is_array()) return LogbookStatus::CORRUPT_LOGBOOK;

    const std::size_t cap = j["max_capacity"].get<std::size_t>();
    const uint32_t fmask = j["filter_mask"].get<uint32_t>();
    const uint64_t nseq = j["next_seq"].get<uint64_t>();
    if (cap < kMinLogCap || cap > kMaxLogCap || fmask > 0x3FFFFu || nseq == 0ULL || j["entries"].size() > cap)
        return LogbookStatus::CORRUPT_LOGBOOK;

    std::vector<LogbookEntry> loaded; loaded.reserve(j["entries"].size());
    uint64_t prev_sq = 0ULL;
    for (const auto& je : j["entries"]) {
        if (!je.is_object() || !je.contains("seq") || !je["seq"].is_number_unsigned() ||
            !je.contains("epoch_ms") || !je["epoch_ms"].is_number_integer() ||
            !je.contains("type") || !je["type"].is_number_unsigned() ||
            !je.contains("user_class") || !je["user_class"].is_number_unsigned() ||
            !je.contains("safety_protected") || !je["safety_protected"].is_boolean() ||
            !je.contains("code") || !je["code"].is_string() ||
            !je.contains("module_name") || !je["module_name"].is_string() ||
            !je.contains("message") || !je["message"].is_string() ||
            !je.contains("kss_timestamp") || !je["kss_timestamp"].is_string()) return LogbookStatus::CORRUPT_LOGBOOK;
        const uint64_t sq = je["seq"].get<uint64_t>();
        const int64_t ems = je["epoch_ms"].get<int64_t>();
        const unsigned tp = je["type"].get<unsigned>(), cl = je["user_class"].get<unsigned>();
        const std::string cd = je["code"].get<std::string>(), md = je["module_name"].get<std::string>(), msg = je["message"].get<std::string>();
        const std::string kts = je["kss_timestamp"].get<std::string>();
        const bool raw_prot = je["safety_protected"].get<bool>(), is_err = (static_cast<LogbookMessageType>(tp) == LogbookMessageType::ERROR_MSG);
        if (sq <= prev_sq || sq >= nseq || ems < 0 || ems > kMaxFormatEpochMs || tp >= 6u || cl >= 3u ||
            !IsSafeAsciiToken(cd, 64) || !IsSafeAsciiToken(md, 64) || !IsValidUtf8NoNulStr(msg, 512) ||
            (is_err && !raw_prot) || kts != FormatKssTimestampMs(ems))
            return LogbookStatus::CORRUPT_LOGBOOK;
        loaded.push_back({sq, ems, kts, cd, md, msg,
                          static_cast<LogbookMessageType>(tp), static_cast<LogbookUserClass>(cl), raw_prot || is_err});
        prev_sq = sq;
    }
    max_capacity_ = cap; filter_.enabled_mask = fmask; next_seq_ = nseq;
    evicted_non_error_ = j["evicted_non_error"].get<uint64_t>();
    overrun_rejected_ = j["overrun_rejected"].get<uint64_t>();
    revision_ = j["revision"].get<uint64_t>();
    entries_ = std::move(loaded);
    return LogbookStatus::OK;
}

uint64_t AuditSharedOutputConflicts(uint64_t robot_job_out_mask64, const std::vector<SubmitIoRule>& rules) noexcept {
    uint64_t sub_mask = 0ULL;
    for (const auto& r : rules)
        if (r.op != SubmitRuleOp::REQUEST_ROB_STOP && r.target_out_pin >= 1u && r.target_out_pin <= 64u)
            sub_mask |= (1ULL << (r.target_out_pin - 1u));
    return robot_job_out_mask64 & sub_mask;
}

void BackgroundSubmitSupervisor::RecomputeStopLatch() noexcept {
    const SubmitStopMode sub_req = snap_.submit_stop_req, plc_req = snap_.plc_stop_req;
    if (sub_req == SubmitStopMode::NONE && plc_req == SubmitStopMode::NONE) {
        snap_.rob_stopped = false; snap_.latched_stop_mode = SubmitStopMode::NONE;
    } else if (!snap_.rob_stopped) {
        snap_.rob_stopped = true;
        if (sub_req != SubmitStopMode::NONE && plc_req != SubmitStopMode::NONE)
            snap_.latched_stop_mode = (sub_req == SubmitStopMode::RAMP_DOWN || plc_req == SubmitStopMode::RAMP_DOWN)
                                      ? SubmitStopMode::RAMP_DOWN : SubmitStopMode::PATH_MAINTAINING;
        else
            snap_.latched_stop_mode = (sub_req != SubmitStopMode::NONE) ? sub_req : plc_req;
    }
}

SubmitStatus BackgroundSubmitSupervisor::ConfigureProgram(const std::vector<SubmitIoRule>& rules, uint64_t robot_job_out_mask64) {
    auto fail_arg = [&](SubmitStatus st) noexcept {
        if (snap_.state == SubmitTaskState::RUNNING) Stop();
        return st;
    };
    if (rules.size() > kMaxSubmitRules) return fail_arg(SubmitStatus::MAX_RULES_EXCEEDED);
    for (const auto& r : rules) {
        if (HasForbiddenMotionOrSafetyWrite(r.raw_statement) || HasForbiddenMotionOrSafetyWrite(r.rule_id)) {
            const auto prev_plc = snap_.plc_stop_req, prev_lat = snap_.latched_stop_mode;
            const bool prev_rob = snap_.rob_stopped;
            rules_.clear(); snap_ = {}; snap_.state = SubmitTaskState::ERROR_STATE;
            snap_.plc_stop_req = prev_plc; snap_.rob_stopped = prev_rob; snap_.latched_stop_mode = prev_lat;
            RecomputeStopLatch();
            return SubmitStatus::FORBIDDEN_MOTION_OR_SAFETY_WRITE;
        }
    }
    uint64_t sub_mask = 0ULL;
    for (std::size_t idx = 0; idx < rules.size(); ++idx) {
        const auto& r = rules[idx];
        if (!IsSafeAsciiToken(r.rule_id, 64) || static_cast<unsigned>(r.op) > 5u || static_cast<unsigned>(r.stop_mode) > 2u)
            return fail_arg(SubmitStatus::INVALID_ARGUMENT);
        for (std::size_t j = 0; j < idx; ++j)
            if (rules[j].rule_id == r.rule_id) return fail_arg(SubmitStatus::INVALID_ARGUMENT);
        if (r.op == SubmitRuleOp::REQUEST_ROB_STOP) {
            if (r.in_a < 1u || r.in_a > 64u || r.target_out_pin != 0u || r.stop_mode == SubmitStopMode::NONE)
                return fail_arg(SubmitStatus::INVALID_ARGUMENT);
        } else {
            if (r.target_out_pin < 1u || r.target_out_pin > 64u || r.stop_mode != SubmitStopMode::NONE)
                return fail_arg(SubmitStatus::INVALID_ARGUMENT);
            if ((r.op != SubmitRuleOp::SET_CONST) && (r.in_a < 1u || r.in_a > 64u))
                return fail_arg(SubmitStatus::INVALID_ARGUMENT);
            if ((r.op == SubmitRuleOp::AND_IN || r.op == SubmitRuleOp::OR_IN) && (r.in_b < 1u || r.in_b > 64u))
                return fail_arg(SubmitStatus::INVALID_ARGUMENT);
            const uint64_t bit = (1ULL << (r.target_out_pin - 1u));
            if ((sub_mask & bit) != 0ULL) return fail_arg(SubmitStatus::INVALID_ARGUMENT);
            sub_mask |= bit;
        }
    }
    rules_ = rules; robot_job_out_mask64_ = robot_job_out_mask64;
    snap_.submit_out_mask64 = sub_mask; snap_.out_values_mask64 = 0ULL;
    snap_.conflict_out_mask64 = robot_job_out_mask64_ & sub_mask;
    snap_.has_output_conflict = (snap_.conflict_out_mask64 != 0ULL);
    snap_.submit_stop_req = SubmitStopMode::NONE; snap_.state = SubmitTaskState::STOPPED;
    RecomputeStopLatch();
    return snap_.has_output_conflict ? SubmitStatus::OUTPUT_CONFLICT : SubmitStatus::OK;
}

SubmitStatus BackgroundSubmitSupervisor::Start() noexcept {
    if (snap_.state == SubmitTaskState::ERROR_STATE) return SubmitStatus::FORBIDDEN_MOTION_OR_SAFETY_WRITE;
    if (snap_.has_output_conflict) return SubmitStatus::OUTPUT_CONFLICT;
    if (snap_.state == SubmitTaskState::DESELECTED) return SubmitStatus::NOT_RUNNING;
    snap_.state = SubmitTaskState::RUNNING;
    return SubmitStatus::OK;
}

void BackgroundSubmitSupervisor::Stop() noexcept {
    if (snap_.state == SubmitTaskState::RUNNING) snap_.state = SubmitTaskState::STOPPED;
    snap_.out_values_mask64 = 0ULL;
}

void BackgroundSubmitSupervisor::Deselect() noexcept {
    const auto prev_plc = snap_.plc_stop_req, prev_lat = snap_.latched_stop_mode;
    const bool prev_rob = snap_.rob_stopped;
    rules_.clear(); snap_ = {}; snap_.state = SubmitTaskState::DESELECTED;
    snap_.plc_stop_req = prev_plc; snap_.rob_stopped = prev_rob; snap_.latched_stop_mode = prev_lat;
    RecomputeStopLatch();
}

void BackgroundSubmitSupervisor::ClearError() noexcept {
    if (snap_.state == SubmitTaskState::ERROR_STATE) Deselect();
}

SubmitStatus BackgroundSubmitSupervisor::UpdateRobotJobOutMask(uint64_t robot_job_out_mask64) noexcept {
    robot_job_out_mask64_ = robot_job_out_mask64;
    snap_.conflict_out_mask64 = robot_job_out_mask64_ & snap_.submit_out_mask64;
    snap_.has_output_conflict = (snap_.conflict_out_mask64 != 0ULL);
    if (snap_.has_output_conflict) {
        if (snap_.state == SubmitTaskState::RUNNING) snap_.state = SubmitTaskState::STOPPED;
        snap_.out_values_mask64 = 0ULL;
        return SubmitStatus::OUTPUT_CONFLICT;
    }
    return SubmitStatus::OK;
}

SubmitStatus BackgroundSubmitSupervisor::StepCycle(uint64_t digital_in_mask64, SubmitStopMode plc_stop_req, SubmitSnapshot* out_snap) noexcept {
    if (static_cast<unsigned>(plc_stop_req) > 2u) return SubmitStatus::INVALID_ARGUMENT;
    snap_.plc_stop_req = plc_stop_req;
    if (snap_.has_output_conflict || snap_.state != SubmitTaskState::RUNNING) {
        RecomputeStopLatch();
        if (out_snap != nullptr) *out_snap = snap_;
        return snap_.has_output_conflict ? SubmitStatus::OUTPUT_CONFLICT : SubmitStatus::NOT_RUNNING;
    }
    uint64_t out_vals = 0ULL;
    SubmitStopMode sub_req = SubmitStopMode::NONE;
    for (const auto& r : rules_) {
        const bool a = (r.in_a >= 1u && r.in_a <= 64u) && ((digital_in_mask64 & (1ULL << (r.in_a - 1u))) != 0ULL);
        const bool b = (r.in_b >= 1u && r.in_b <= 64u) && ((digital_in_mask64 & (1ULL << (r.in_b - 1u))) != 0ULL);
        if (r.op == SubmitRuleOp::REQUEST_ROB_STOP) {
            if (a && sub_req == SubmitStopMode::NONE) sub_req = r.stop_mode;
            else if (a && r.stop_mode == SubmitStopMode::RAMP_DOWN) sub_req = SubmitStopMode::RAMP_DOWN;
        } else {
            bool val = (r.op == SubmitRuleOp::COPY_IN) ? a : ((r.op == SubmitRuleOp::NOT_IN) ? !a :
                       ((r.op == SubmitRuleOp::AND_IN) ? (a && b) : ((r.op == SubmitRuleOp::OR_IN) ? (a || b) : r.const_val)));
            if (val) out_vals |= (1ULL << (r.target_out_pin - 1u));
        }
    }
    snap_.out_values_mask64 = out_vals; snap_.submit_stop_req = sub_req;
    RecomputeStopLatch(); ++snap_.cycle_count;
    if (out_snap != nullptr) *out_snap = snap_;
    return SubmitStatus::OK;
}

Cia402State Cia402DriveStateMachine::DecodeStatuswordState(uint16_t sw) noexcept {
    const uint16_t m4 = static_cast<uint16_t>(sw & 0x004Fu), m6 = static_cast<uint16_t>(sw & 0x006Fu);
    if (m4 == 0x000Fu) return Cia402State::FAULT_REACTION_ACTIVE;
    if (m4 == 0x0008u) return Cia402State::FAULT;
    if (m4 == 0x0040u) return Cia402State::SWITCH_ON_DISABLED;
    if (m6 == 0x0027u) return Cia402State::OPERATION_ENABLED;
    if (m6 == 0x0007u) return Cia402State::QUICK_STOP_ACTIVE;
    if (m6 == 0x0023u) return Cia402State::SWITCHED_ON;
    if (m6 == 0x0021u) return Cia402State::READY_TO_SWITCH_ON;
    return (m4 == 0x0000u) ? Cia402State::NOT_READY_TO_SWITCH_ON : Cia402State::FAULT;
}

Cia402Snapshot Cia402DriveStateMachine::Step(uint16_t cw, bool hw_fault_pin, bool estop_active, bool dc_bus_ready) noexcept {
    const bool reset_bit = (cw & 0x0080u) != 0u, rising_reset = reset_bit && !prev_reset_bit_;
    prev_reset_bit_ = reset_bit;
    snap_.last_controlword_0x6040 = cw; snap_.shortcut_rejected = false; snap_.reset_edge_accepted = false;
    if (!booted_) { booted_ = true; snap_.state = Cia402State::SWITCH_ON_DISABLED; }

    if (hw_fault_pin) {
        snap_.state = (snap_.state == Cia402State::FAULT_REACTION_ACTIVE || snap_.state == Cia402State::FAULT)
                      ? Cia402State::FAULT : Cia402State::FAULT_REACTION_ACTIVE;
    } else if (snap_.state == Cia402State::FAULT_REACTION_ACTIVE) {
        snap_.state = Cia402State::FAULT;
    } else if (snap_.state == Cia402State::FAULT) {
        if (!estop_active && rising_reset) { snap_.state = Cia402State::SWITCH_ON_DISABLED; snap_.reset_edge_accepted = true; }
    } else if (estop_active || !dc_bus_ready || (cw & 0x0002u) == 0u) {
        snap_.state = Cia402State::SWITCH_ON_DISABLED;
    } else if ((cw & 0x0006u) == 0x0002u) {
        snap_.state = (snap_.state == Cia402State::OPERATION_ENABLED || snap_.state == Cia402State::QUICK_STOP_ACTIVE)
                      ? Cia402State::QUICK_STOP_ACTIVE : Cia402State::SWITCH_ON_DISABLED;
    } else if (!reset_bit) {
        if ((cw & 0x0007u) == 0x0006u) {
            if (snap_.state == Cia402State::SWITCH_ON_DISABLED || snap_.state == Cia402State::SWITCHED_ON || snap_.state == Cia402State::OPERATION_ENABLED)
                snap_.state = Cia402State::READY_TO_SWITCH_ON;
            else if (snap_.state == Cia402State::QUICK_STOP_ACTIVE) snap_.state = Cia402State::SWITCH_ON_DISABLED;
        } else if ((cw & 0x000Fu) == 0x0007u) {
            if (snap_.state == Cia402State::SWITCH_ON_DISABLED || snap_.state == Cia402State::QUICK_STOP_ACTIVE) snap_.shortcut_rejected = true;
            else if (snap_.state == Cia402State::READY_TO_SWITCH_ON || snap_.state == Cia402State::OPERATION_ENABLED) snap_.state = Cia402State::SWITCHED_ON;
        } else if ((cw & 0x000Fu) == 0x000Fu) {
            if (snap_.state == Cia402State::SWITCHED_ON) snap_.state = Cia402State::OPERATION_ENABLED;
            else if (snap_.state != Cia402State::OPERATION_ENABLED) snap_.shortcut_rejected = true;
        }
    } else {
        snap_.state = Cia402State::SWITCH_ON_DISABLED;
    }
    snap_.operation_enabled = (snap_.state == Cia402State::OPERATION_ENABLED);
    snap_.fault_latched = (snap_.state == Cia402State::FAULT || snap_.state == Cia402State::FAULT_REACTION_ACTIVE);
    snap_.statusword_0x6041 = EncodeStatusword(snap_.state, dc_bus_ready);
    return snap_;
}

}  // namespace robotcontroller::planning
