#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <set>

namespace robotcontroller::planning {
namespace {
constexpr std::uintmax_t kMaxRegFileBytes = 262144u, kMaxSafetyCopyBytes = 16u * 1024u * 1024u;
constexpr uint64_t kMaxPayloadRev = 999999999999ULL;

double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool IsFin(double v) noexcept { return std::isfinite(v); }
std::string PathUtf8(const std::filesystem::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
constexpr uint32_t RotR32(uint32_t x, unsigned n) noexcept { return (x >> n) | (x << (32u - n)); }

bool ParsePayloadRev(const std::string& fn, uint64_t& out_rev) noexcept {
    constexpr std::size_t kPL = 12u, kSL = 5u;
    if (fn.size() <= kPL + kSL || fn.compare(0, kPL, "payload_rev_") != 0 || fn.compare(fn.size() - kSL, kSL, ".json") != 0) return false;
    const std::size_t digits = fn.size() - kPL - kSL;
    if (digits == 0u || digits > 12u) return false;
    uint64_t v = 0;
    for (std::size_t i = 0; i < digits; ++i) {
        const char c = fn[kPL + i]; if (c < '0' || c > '9') return false;
        v = v * 10ULL + static_cast<uint64_t>(c - '0');
    }
    return v > 0ULL && v <= kMaxPayloadRev && (out_rev = v, true);
}
bool JsonNum(const nlohmann::json& j, const char* k, double& out) noexcept {
    if (!j.contains(k) || !j[k].is_number()) return false;
    const double v = j[k].get<double>(); return IsFin(v) && (out = CleanZero(v), true);
}
template <std::size_t N> bool JsonArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    if (!j.contains(k) || !j[k].is_array() || j[k].size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!j[k][i].is_number() || !IsFin(j[k][i].get<double>())) return false; out[i] = CleanZero(j[k][i].get<double>()); }
    return true;
}
bool WriteStagedBinary(const std::filesystem::path& target, const std::string& bytes) {
    std::error_code ec; auto tmp = target; tmp += ".tmp";
    if (std::filesystem::exists(target, ec) || ec || std::filesystem::exists(tmp, ec) || ec) return false;
    { std::ofstream out(tmp, std::ios::binary | std::ios::trunc); if (!out.is_open()) return false;
      out.write(bytes.data(), static_cast<std::streamsize>(bytes.size())); out.flush(); if (!out.good()) return false; }
    std::filesystem::rename(tmp, target, ec); return !ec;
}
bool ReadFileBounded(const std::filesystem::path& p, std::uintmax_t max_bytes, std::string& out_bytes) {
    std::error_code ec; if (!std::filesystem::is_regular_file(p, ec) || ec) return false;
    const auto sz = std::filesystem::file_size(p, ec); if (ec || sz > max_bytes) return false;
    std::ifstream in(p, std::ios::binary); if (!in.is_open()) return false;
    out_bytes.resize(static_cast<std::size_t>(sz));
    if (sz > 0u) in.read(&out_bytes[0], static_cast<std::streamsize>(sz));
    return !in.bad() && static_cast<std::uintmax_t>(in.gcount()) == sz;
}
PayloadRegistryStatus LoadModelPayloadCatalog(const std::filesystem::path& model_dir, const std::string& model_id,
    uint64_t& out_rev, robotcore::safety::RatedPayloadEnvelopePod& out_env, std::vector<ToolPayloadRecord>& out_tools) {
    out_rev = 0; out_tools.clear(); std::error_code ec;
    if (!std::filesystem::exists(model_dir, ec)) return ec ? PayloadRegistryStatus::IO_ERROR : PayloadRegistryStatus::NOT_FOUND;
    if (!std::filesystem::is_directory(model_dir, ec) || ec) return PayloadRegistryStatus::CORRUPT_REGISTRY;
    uint64_t max_r = 0; std::filesystem::path max_p; std::vector<uint64_t> seen;
    for (std::filesystem::directory_iterator it(model_dir, ec), end; !ec && it != end; it.increment(ec)) {
        const bool is_reg = it->is_regular_file(ec);
        if (ec || !is_reg) return ec ? PayloadRegistryStatus::IO_ERROR : PayloadRegistryStatus::CORRUPT_REGISTRY;
        const std::string fn = PathUtf8(it->path().filename());
        if (fn.size() >= 4u && fn.compare(fn.size() - 4u, 4u, ".tmp") == 0) continue;
        uint64_t rv = 0;
        if (!ParsePayloadRev(fn, rv) || std::find(seen.begin(), seen.end(), rv) != seen.end()) return PayloadRegistryStatus::CORRUPT_REGISTRY;
        seen.push_back(rv); if (rv > max_r) { max_r = rv; max_p = it->path(); }
    }
    if (ec) return PayloadRegistryStatus::IO_ERROR;
    if (max_r == 0ULL) return PayloadRegistryStatus::NOT_FOUND;
    std::string raw; if (!ReadFileBounded(max_p, kMaxRegFileBytes, raw) || raw.empty()) return PayloadRegistryStatus::CORRUPT_REGISTRY;
    const auto j = nlohmann::json::parse(raw, nullptr, false);
    if (j.is_discarded() || !j.is_object() || !j.contains("schema_version") || !j["schema_version"].is_string()) return PayloadRegistryStatus::CORRUPT_REGISTRY;
    const std::string sv = j["schema_version"].get<std::string>();
    if (sv != "tool-payload-registry/0.1")
        return (sv.compare(0, 22, "tool-payload-registry/") == 0) ? PayloadRegistryStatus::UNSUPPORTED_VERSION : PayloadRegistryStatus::CORRUPT_REGISTRY;
    if (!j.contains("revision") || !j["revision"].is_number_unsigned() || j["revision"].get<uint64_t>() != max_r ||
        !j.contains("model_id") || !j["model_id"].is_string() || j["model_id"].get<std::string>() != model_id ||
        !j.contains("units") || !j["units"].is_object() || j["units"].value("mass", "") != "kg" ||
        j["units"].value("length", "") != "mm" || j["units"].value("moment", "") != "Nm" || j["units"].value("inertia", "") != "kgm2" ||
        !j.contains("rated_envelope") || !j["rated_envelope"].is_object() || !j.contains("tools") || !j["tools"].is_array() ||
        j["tools"].size() > ToolCatalogRegistry::kMaxTools) return PayloadRegistryStatus::CORRUPT_REGISTRY;
    const auto& ej = j["rated_envelope"]; robotcore::safety::RatedPayloadEnvelopePod env{};
    if (!JsonNum(ej, "rated_mass_kg", env.rated_mass_kg) || !JsonNum(ej, "max_radial_moment_nm", env.max_radial_moment_nm) ||
        !JsonNum(ej, "max_axial_moment_nm", env.max_axial_moment_nm) || !JsonNum(ej, "max_static_moment_nm", env.max_static_moment_nm) ||
        !JsonNum(ej, "max_flange_inertia_kgm2", env.max_flange_inertia_kgm2) || !JsonNum(ej, "min_derating_scale", env.min_derating_scale))
        return PayloadRegistryStatus::CORRUPT_REGISTRY;
    robotcore::safety::ToolPayloadPod zero_p{}; zero_p.load_verified = true;
    if (robotcore::safety::EvaluateToolPayloadEnvelope(env, zero_p).verdict != robotcore::safety::PayloadVerdict::VALID) return PayloadRegistryStatus::CORRUPT_REGISTRY;
    std::vector<ToolPayloadRecord> tools; tools.reserve(j["tools"].size()); std::set<std::string> ids;
    for (const auto& tj : j["tools"]) {
        if (!tj.is_object() || !tj.contains("tcp_id") || !tj["tcp_id"].is_string() || !tj.contains("load_verified") || !tj["load_verified"].is_boolean())
            return PayloadRegistryStatus::CORRUPT_REGISTRY;
        ToolPayloadRecord r{}; r.tcp_id = tj["tcp_id"].get<std::string>(); r.payload.load_verified = tj["load_verified"].get<bool>();
        if (!IsSafeCatalogId(r.tcp_id) || !ids.insert(r.tcp_id).second || !JsonNum(tj, "mass_kg", r.payload.mass_kg) ||
            !JsonArr<3>(tj, "cog_xyz_mm", r.payload.cog_xyz_mm) || !JsonArr<3>(tj, "principal_inertia_kgm2", r.payload.principal_inertia_kgm2))
            return PayloadRegistryStatus::CORRUPT_REGISTRY;
        tools.push_back(std::move(r));
    }
    out_rev = max_r; out_env = env; out_tools = std::move(tools); return PayloadRegistryStatus::OK;
}
}  // namespace

const char* ToString(PayloadRegistryStatus st) noexcept {
    static const char* const k[] = {"OK", "INVALID_ARGUMENT", "NOT_FOUND", "IO_ERROR", "CORRUPT_REGISTRY", "UNSUPPORTED_VERSION", "UNVERIFIED_LOAD", "PAYLOAD_OVERLOAD"};
    return static_cast<unsigned>(st) < 8u ? k[static_cast<unsigned>(st)] : "INVALID_ARGUMENT";
}
const char* ToString(CellGateVerdict v) noexcept {
    static const char* const k[] = {"PERMITTED", "ESTOP_ACTIVE", "PAYLOAD_FAULT", "USER_SAF_OPEN", "DEADMAN_RELEASED", "T1_SPEED_EXCEEDED", "INVALID_SPEED", "AUT_EXT_NOT_READY"};
    return static_cast<unsigned>(v) < 8u ? k[static_cast<unsigned>(v)] : "INVALID_SPEED";
}
const char* ToString(AutExtFaultCode fc) noexcept {
    static const char* const k[] = {"NONE", "INVALID_CONFIG", "SHIPPING_1025_MOVE_ENABLE_BLOCKED", "NOT_EXT_MODE", "ESTOP_ACTIVE", "USER_SAF_OPEN",
                                    "PAYLOAD_FAULT", "MOVE_ENABLE_LOW", "DRIVES_OFF_ACTIVE", "PGNO_PARITY_ERROR", "PGNO_DECODE_ERROR", "PGNO_NOT_ALLOWLISTED"};
    return static_cast<unsigned>(fc) < 12u ? k[static_cast<unsigned>(fc)] : "INVALID_CONFIG";
}

std::string ComputeSha256Hex(const void* data, std::size_t size) {
    static constexpr std::array<uint32_t, 64> kK{
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};
    std::array<uint32_t, 8> h{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    const auto* bytes = static_cast<const uint8_t*>(data);
    auto proc = [&](const uint8_t blk[64]) noexcept {
        uint32_t w[64]{};
        for (int i = 0; i < 16; ++i)
            w[i] = (static_cast<uint32_t>(blk[4 * i]) << 24) | (static_cast<uint32_t>(blk[4 * i + 1]) << 16) | (static_cast<uint32_t>(blk[4 * i + 2]) << 8) | static_cast<uint32_t>(blk[4 * i + 3]);
        for (int i = 16; i < 64; ++i)
            w[i] = w[i - 16] + (RotR32(w[i - 15], 7) ^ RotR32(w[i - 15], 18) ^ (w[i - 15] >> 3)) + w[i - 7] + (RotR32(w[i - 2], 17) ^ RotR32(w[i - 2], 19) ^ (w[i - 2] >> 10));
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t t1 = hh + (RotR32(e, 6) ^ RotR32(e, 11) ^ RotR32(e, 25)) + ((e & f) ^ ((~e) & g)) + kK[static_cast<std::size_t>(i)] + w[i];
            const uint32_t t2 = (RotR32(a, 2) ^ RotR32(a, 13) ^ RotR32(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
            hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        for (int i = 0; i < 8; ++i) h[static_cast<std::size_t>(i)] += std::array<uint32_t, 8>{a, b, c, d, e, f, g, hh}[static_cast<std::size_t>(i)];
    };
    std::size_t off = 0;
    while (bytes != nullptr && off + 64u <= size) { proc(bytes + off); off += 64u; }
    uint8_t tail[128]{}; const std::size_t rem = (bytes != nullptr) ? (size - off) : 0u;
    if (rem > 0u) std::memcpy(tail, bytes + off, rem);
    tail[rem] = 0x80u; const std::size_t pad_blocks = (rem < 56u) ? 1u : 2u; const uint64_t bit_len = static_cast<uint64_t>(size) * 8ULL;
    for (int i = 0; i < 8; ++i) tail[pad_blocks * 64u - 1u - static_cast<std::size_t>(i)] = static_cast<uint8_t>((bit_len >> (8 * i)) & 0xFFu);
    proc(tail); if (pad_blocks == 2u) proc(tail + 64u);
    char hex[65]{}; for (int i = 0; i < 8; ++i) std::snprintf(hex + 8 * i, 9, "%08x", h[static_cast<std::size_t>(i)]);
    return std::string(hex, 64u);
}

ToolPayloadRegistry::ToolPayloadRegistry(std::filesystem::path root_dir) : root_dir_(std::move(root_dir)) {}
void ToolPayloadRegistry::ConfigurePath(std::filesystem::path root_dir) { root_dir_ = std::move(root_dir); }

PayloadRegistryStatus ToolPayloadRegistry::UpsertToolPayload(const std::string& model_id, const robotcore::safety::RatedPayloadEnvelopePod& rated_env,
    const ToolPayloadRecord& record, robotcore::safety::PayloadEvaluationPod& out_eval, uint64_t* out_revision) {
    try {
        out_eval = {};
        if (root_dir_.empty() || !IsSafeCatalogId(model_id) || !IsSafeCatalogId(record.tcp_id)) return PayloadRegistryStatus::INVALID_ARGUMENT;
        auto phys = record.payload; phys.load_verified = true;
        const auto pev = robotcore::safety::EvaluateToolPayloadEnvelope(rated_env, phys);
        out_eval = record.payload.load_verified ? pev : robotcore::safety::EvaluateToolPayloadEnvelope(rated_env, record.payload);
        if (pev.verdict == robotcore::safety::PayloadVerdict::MASS_OVERLOAD || pev.verdict == robotcore::safety::PayloadVerdict::MOMENT_OVERLOAD ||
            pev.verdict == robotcore::safety::PayloadVerdict::INERTIA_OVERLOAD) return PayloadRegistryStatus::PAYLOAD_OVERLOAD;
        if (pev.verdict != robotcore::safety::PayloadVerdict::VALID) return PayloadRegistryStatus::INVALID_ARGUMENT;
        const auto mdir = root_dir_ / model_id; uint64_t cur_rev = 0; robotcore::safety::RatedPayloadEnvelopePod cur_env{}; std::vector<ToolPayloadRecord> tools;
        const auto ls = LoadModelPayloadCatalog(mdir, model_id, cur_rev, cur_env, tools);
        if (ls != PayloadRegistryStatus::OK && ls != PayloadRegistryStatus::NOT_FOUND) return ls;
        bool found = false;
        for (auto& t : tools) if (t.tcp_id == record.tcp_id) { t = record; found = true; break; }
        if (!found) { if (tools.size() >= ToolCatalogRegistry::kMaxTools) return PayloadRegistryStatus::INVALID_ARGUMENT; tools.push_back(record); }
        std::error_code ec; std::filesystem::create_directories(mdir, ec);
        if (ec || !std::filesystem::is_directory(mdir, ec)) return PayloadRegistryStatus::IO_ERROR;
        const uint64_t next_rev = cur_rev + 1ULL; if (next_rev == 0ULL || next_rev > kMaxPayloadRev) return PayloadRegistryStatus::IO_ERROR;
        char fn[64]{}; std::snprintf(fn, sizeof(fn), "payload_rev_%06llu.json", static_cast<unsigned long long>(next_rev));
        nlohmann::json tarr = nlohmann::json::array();
        for (const auto& t : tools) tarr.push_back({{"tcp_id", t.tcp_id}, {"mass_kg", CleanZero(t.payload.mass_kg)},
            {"cog_xyz_mm", t.payload.cog_xyz_mm}, {"principal_inertia_kgm2", t.payload.principal_inertia_kgm2}, {"load_verified", t.payload.load_verified}});
        const std::string body = nlohmann::json{{"schema_version", "tool-payload-registry/0.1"}, {"revision", next_rev}, {"model_id", model_id},
            {"units", {{"mass", "kg"}, {"length", "mm"}, {"moment", "Nm"}, {"inertia", "kgm2"}}},
            {"rated_envelope", {{"rated_mass_kg", rated_env.rated_mass_kg}, {"max_radial_moment_nm", rated_env.max_radial_moment_nm},
                {"max_axial_moment_nm", rated_env.max_axial_moment_nm}, {"max_static_moment_nm", rated_env.max_static_moment_nm},
                {"max_flange_inertia_kgm2", rated_env.max_flange_inertia_kgm2}, {"min_derating_scale", rated_env.min_derating_scale}}},
            {"tools", std::move(tarr)}}.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) + "\n";
        if (!WriteStagedBinary(mdir / fn, body)) return PayloadRegistryStatus::IO_ERROR;
        if (out_revision != nullptr) *out_revision = next_rev;
        return record.payload.load_verified ? PayloadRegistryStatus::OK : PayloadRegistryStatus::UNVERIFIED_LOAD;
    } catch (...) { return PayloadRegistryStatus::IO_ERROR; }
}

PayloadRegistryStatus ToolPayloadRegistry::EvaluateToolFromDisk(const std::string& model_id, const std::string& tcp_id,
    robotcore::safety::RatedPayloadEnvelopePod& out_env, ToolPayloadRecord& out_record, robotcore::safety::PayloadEvaluationPod& out_eval, uint64_t* out_revision) const {
    try {
        out_eval = {};
        if (root_dir_.empty() || !IsSafeCatalogId(model_id) || !IsSafeCatalogId(tcp_id)) return PayloadRegistryStatus::INVALID_ARGUMENT;
        uint64_t rev = 0; std::vector<ToolPayloadRecord> tools;
        const auto ls = LoadModelPayloadCatalog(root_dir_ / model_id, model_id, rev, out_env, tools);
        if (ls != PayloadRegistryStatus::OK) return ls;
        if (out_revision != nullptr) *out_revision = rev;
        for (const auto& t : tools) if (t.tcp_id == tcp_id) {
            auto phys = t.payload; phys.load_verified = true;
            const auto pev = robotcore::safety::EvaluateToolPayloadEnvelope(out_env, phys);
            out_eval = t.payload.load_verified ? pev : robotcore::safety::EvaluateToolPayloadEnvelope(out_env, t.payload);
            if (pev.verdict == robotcore::safety::PayloadVerdict::MASS_OVERLOAD || pev.verdict == robotcore::safety::PayloadVerdict::MOMENT_OVERLOAD ||
                pev.verdict == robotcore::safety::PayloadVerdict::INERTIA_OVERLOAD) return PayloadRegistryStatus::PAYLOAD_OVERLOAD;
            if (pev.verdict != robotcore::safety::PayloadVerdict::VALID) return PayloadRegistryStatus::CORRUPT_REGISTRY;
            out_record = t; return t.payload.load_verified ? PayloadRegistryStatus::OK : PayloadRegistryStatus::UNVERIFIED_LOAD;
        }
        return PayloadRegistryStatus::NOT_FOUND;
    } catch (...) { return PayloadRegistryStatus::CORRUPT_REGISTRY; }
}

AutExtFaultCode CellModeAndAutExtEngine::Configure(const AutExtConfig& cfg) {
    auto reject = [&]() { snap_ = {}; snap_.configured = false; snap_.stopmess = true; snap_.fault_code = AutExtFaultCode::INVALID_CONFIG;
        prev_drives_on_ = prev_conf_mess_ = prev_ext_start_ = pgno_latched_ = false; return AutExtFaultCode::INVALID_CONFIG; };
    const unsigned pt = static_cast<unsigned>(cfg.pgno_type), pp = static_cast<unsigned>(cfg.pgno_parity);
    if (cfg.move_enable_input_index < 1u || cfg.move_enable_input_index > 4096u || pt < 1u || pt > 3u || pp > 2u ||
        cfg.pgno_length < 1u || cfg.pgno_length > 16u || (cfg.pgno_type == PgnoType::BCD && (cfg.pgno_length % 4u) != 0u) ||
        cfg.allowlist.empty() || cfg.allowlist.size() > 64u) return reject();
    uint32_t max_pgno = 0xFFFFu;
    if (cfg.pgno_type == PgnoType::BINARY && cfg.pgno_length < 16u) max_pgno = (1u << cfg.pgno_length) - 1u;
    else if (cfg.pgno_type == PgnoType::ONE_OF_N) max_pgno = cfg.pgno_length;
    else if (cfg.pgno_type == PgnoType::BCD) { max_pgno = 1u; for (uint8_t d = 0; d < cfg.pgno_length / 4u; ++d) max_pgno *= 10u; max_pgno -= 1u; }
    std::set<uint16_t> seen_pg;
    for (const auto& s : cfg.allowlist) if (s.pgno == 0u || s.pgno > max_pgno || !IsSafeCatalogId(s.job_id) || !seen_pg.insert(s.pgno).second) return reject();
    cfg_ = cfg; snap_ = {}; snap_.configured = true; snap_.stopmess = true;
    prev_drives_on_ = prev_conf_mess_ = prev_ext_start_ = pgno_latched_ = false;
    snap_.fault_code = (cfg_.check_move_enable && cfg_.move_enable_input_index == 1025u) ? AutExtFaultCode::SHIPPING_1025_MOVE_ENABLE_BLOCKED : AutExtFaultCode::NONE;
    return snap_.fault_code;
}

CellGateVerdict CellModeAndAutExtEngine::EvaluateMotionGate(jobs::OperationMode mode, const CellSafetyInputs& in) const noexcept {
    if (!IsFin(in.commanded_tcp_speed_mm_s) || in.commanded_tcp_speed_mm_s < 0.0) return CellGateVerdict::INVALID_SPEED;
    if (in.estop_active) return CellGateVerdict::ESTOP_ACTIVE;
    if (!in.payload_gate_ok) return CellGateVerdict::PAYLOAD_FAULT;
    switch (mode) {
        case jobs::OperationMode::MANUAL_T1:
            return !in.deadman_pressed ? CellGateVerdict::DEADMAN_RELEASED : ((in.commanded_tcp_speed_mm_s <= 250.0) ? CellGateVerdict::PERMITTED : CellGateVerdict::T1_SPEED_EXCEEDED);
        case jobs::OperationMode::MANUAL_T2:
            return !in.user_saf_closed ? CellGateVerdict::USER_SAF_OPEN : (in.deadman_pressed ? CellGateVerdict::PERMITTED : CellGateVerdict::DEADMAN_RELEASED);
        case jobs::OperationMode::AUTO:
            return in.user_saf_closed ? CellGateVerdict::PERMITTED : CellGateVerdict::USER_SAF_OPEN;
        case jobs::OperationMode::EXT:
            if (!in.user_saf_closed) return CellGateVerdict::USER_SAF_OPEN;
            return (snap_.configured && snap_.peri_rdy && !snap_.stopmess && snap_.fault_code == AutExtFaultCode::NONE) ? CellGateVerdict::PERMITTED : CellGateVerdict::AUT_EXT_NOT_READY;
    }
    return CellGateVerdict::INVALID_SPEED;
}

AutExtFaultCode CellModeAndAutExtEngine::DecodeAndValidatePgno(uint16_t pgno_bits, bool parity_bit, uint16_t& out_pgno, std::string& out_job_id) const {
    out_pgno = 0; out_job_id.clear();
    if (!snap_.configured) return AutExtFaultCode::INVALID_CONFIG;
    if (cfg_.pgno_length < 16u && (pgno_bits >> cfg_.pgno_length) != 0u) return AutExtFaultCode::PGNO_DECODE_ERROR;
    unsigned ones = parity_bit ? 1u : 0u;
    for (uint16_t b = pgno_bits; b != 0u; b &= static_cast<uint16_t>(b - 1u)) ++ones;
    if ((cfg_.pgno_parity == PgnoParityMode::EVEN && (ones & 1u) != 0u) || (cfg_.pgno_parity == PgnoParityMode::ODD && (ones & 1u) == 0u))
        return AutExtFaultCode::PGNO_PARITY_ERROR;
    uint32_t dec = 0;
    if (cfg_.pgno_type == PgnoType::BINARY) dec = pgno_bits;
    else if (cfg_.pgno_type == PgnoType::BCD) {
        uint32_t m = 1u;
        for (uint8_t n = 0; n < cfg_.pgno_length / 4u; ++n, m *= 10u) {
            const uint32_t d = (pgno_bits >> (4u * n)) & 0xFu; if (d > 9u) return AutExtFaultCode::PGNO_DECODE_ERROR;
            dec += d * m;
        }
    } else {
        unsigned bit_cnt = 0, bit_idx = 0;
        for (uint8_t i = 0; i < cfg_.pgno_length; ++i) if (((pgno_bits >> i) & 1u) != 0u) { ++bit_cnt; bit_idx = i + 1u; }
        if (bit_cnt != 1u) return AutExtFaultCode::PGNO_DECODE_ERROR;
        dec = bit_idx;
    }
    if (dec == 0u || dec > 0xFFFFu) return AutExtFaultCode::PGNO_DECODE_ERROR;
    for (const auto& s : cfg_.allowlist) if (s.pgno == static_cast<uint16_t>(dec)) { out_pgno = s.pgno; out_job_id = s.job_id; return AutExtFaultCode::NONE; }
    return AutExtFaultCode::PGNO_NOT_ALLOWLISTED;
}

const AutExtSnapshot& CellModeAndAutExtEngine::StepPlcHandshake(
    jobs::OperationMode mode, const CellSafetyInputs& safety_in, const AutExtPlcInputs& plc_in, bool job_running) {
    const bool drives_on_rise = plc_in.drives_on && !prev_drives_on_, conf_mess_rise = plc_in.conf_mess && !prev_conf_mess_, ext_start_rise = plc_in.ext_start && !prev_ext_start_;
    prev_drives_on_ = plc_in.drives_on; prev_conf_mess_ = plc_in.conf_mess; prev_ext_start_ = plc_in.ext_start; snap_.start_triggered = false;
    auto trip = [&](AutExtFaultCode fc) -> const AutExtSnapshot& {
        snap_.fault_code = fc; snap_.peri_rdy = false; snap_.stopmess = true; snap_.pro_act = false; snap_.pgno_req = false; pgno_latched_ = false; return snap_;
    };
    if (!snap_.configured) return trip(AutExtFaultCode::INVALID_CONFIG);
    if (cfg_.check_move_enable && cfg_.move_enable_input_index == 1025u) return trip(AutExtFaultCode::SHIPPING_1025_MOVE_ENABLE_BLOCKED);
    if (safety_in.estop_active) return trip(AutExtFaultCode::ESTOP_ACTIVE);
    if (!safety_in.payload_gate_ok) return trip(AutExtFaultCode::PAYLOAD_FAULT);
    if (mode != jobs::OperationMode::EXT) return trip(AutExtFaultCode::NOT_EXT_MODE);
    if (!safety_in.user_saf_closed) return trip(AutExtFaultCode::USER_SAF_OPEN);
    if (!plc_in.drives_off_n) return trip(AutExtFaultCode::DRIVES_OFF_ACTIVE);
    if (cfg_.check_move_enable && !plc_in.move_enable) return trip(AutExtFaultCode::MOVE_ENABLE_LOW);
    if (drives_on_rise) snap_.peri_rdy = true;
    if (conf_mess_rise) { snap_.stopmess = false; snap_.fault_code = AutExtFaultCode::NONE; }
    if (!snap_.peri_rdy || snap_.stopmess) { snap_.pro_act = false; snap_.pgno_req = false; return snap_; }
    if (job_running) { snap_.pro_act = true; snap_.pgno_req = false; return snap_; }
    snap_.pro_act = false; snap_.pgno_req = true;
    if (!plc_in.pgno_valid) pgno_latched_ = false;
    else {
        uint16_t pg = 0; std::string jid; const auto fc = DecodeAndValidatePgno(plc_in.pgno_bits, plc_in.pgno_parity_bit, pg, jid);
        if (fc != AutExtFaultCode::NONE) { snap_.fault_code = fc; snap_.stopmess = true; snap_.pgno_req = false; pgno_latched_ = false; snap_.decoded_pgno = 0; snap_.selected_job_id.clear(); return snap_; }
        snap_.decoded_pgno = pg; snap_.selected_job_id = std::move(jid); pgno_latched_ = true;
    }
    if (ext_start_rise && pgno_latched_ && !snap_.selected_job_id.empty()) { snap_.start_triggered = true; snap_.pro_act = true; snap_.pgno_req = false; }
    return snap_;
}

void CellModeAndAutExtEngine::NotifyJobEnded() noexcept {
    snap_.pro_act = false; snap_.start_triggered = false; pgno_latched_ = false;
    snap_.pgno_req = snap_.configured && snap_.peri_rdy && !snap_.stopmess && (snap_.fault_code == AutExtFaultCode::NONE);
}

PayloadRegistryStatus SupportBundleExporter::ExportBundle(const std::filesystem::path& bundle_dir, const SupportBundleInput& in) {
    try {
        if (bundle_dir.empty() || !IsSafeCatalogId(in.bundle_id) || !IsSafeCatalogId(in.robot_model_id) || !IsSafeCatalogId(in.active_tcp_id))
            return PayloadRegistryStatus::INVALID_ARGUMENT;
        std::error_code ec; if (std::filesystem::exists(bundle_dir / "manifest.json", ec) || ec) return PayloadRegistryStatus::IO_ERROR;
        std::filesystem::create_directories(bundle_dir, ec); if (ec || !std::filesystem::is_directory(bundle_dir, ec)) return PayloadRegistryStatus::IO_ERROR;
        std::vector<std::pair<std::string, std::string>> files;
        files.emplace_back("support_info.json", nlohmann::json{{"schema_version", "support-info/0.1"}, {"bundle_id", in.bundle_id}, {"exported_ts_ns", in.exported_ts_ns},
            {"sdk_version", "0.9.0"}, {"robot_model_id", in.robot_model_id}, {"active_tcp_id", in.active_tcp_id}, {"operation_mode", jobs::ToString(in.mode)}, {"user_saf_closed", in.user_saf_closed}}.dump(2) + "\n");
        files.emplace_back("cycle_timing.json", nlohmann::json{{"schema_version", "cycle-timing/0.1"}, {"valid", in.timing_stats.valid}, {"sample_count", in.timing_stats.sample_count},
            {"target_period_ns", in.timing_stats.target_period_ns}, {"total_cycles", in.timing_stats.total_cycles}, {"overrun_cycles", in.timing_stats.overrun_cycles},
            {"p50_period_ns", in.timing_stats.p50_period_ns}, {"p99_period_ns", in.timing_stats.p99_period_ns}, {"max_period_ns", in.timing_stats.max_period_ns},
            {"p99_jitter_ns", in.timing_stats.p99_jitter_ns}, {"max_jitter_ns", in.timing_stats.max_jitter_ns}, {"p99_work_ns", in.timing_stats.p99_work_ns}, {"max_work_ns", in.timing_stats.max_work_ns}}.dump(2) + "\n");
        files.emplace_back("aut_ext_snapshot.json", nlohmann::json{{"schema_version", "aut-ext-snapshot/0.1"}, {"move_enable_input_index", in.aut_ext_cfg.move_enable_input_index},
            {"check_move_enable", in.aut_ext_cfg.check_move_enable}, {"pgno_type", static_cast<unsigned>(in.aut_ext_cfg.pgno_type)}, {"pgno_length", in.aut_ext_cfg.pgno_length},
            {"fault_code", ToString(in.aut_ext_snap.fault_code)}, {"configured", in.aut_ext_snap.configured}, {"peri_rdy", in.aut_ext_snap.peri_rdy}, {"stopmess", in.aut_ext_snap.stopmess},
            {"pro_act", in.aut_ext_snap.pro_act}, {"pgno_req", in.aut_ext_snap.pgno_req}, {"decoded_pgno", in.aut_ext_snap.decoded_pgno}, {"selected_job_id", in.aut_ext_snap.selected_job_id}}.dump(2) + "\n");
        files.emplace_back("payload_snapshot.json", nlohmann::json{{"schema_version", "payload-snapshot/0.1"}, {"payload_revision", in.payload_revision},
            {"mass_kg", CleanZero(in.active_payload.mass_kg)}, {"cog_xyz_mm", in.active_payload.cog_xyz_mm}, {"principal_inertia_kgm2", in.active_payload.principal_inertia_kgm2},
            {"load_verified", in.active_payload.load_verified}, {"verdict", robotcore::safety::ToString(in.payload_eval.verdict)},
            {"utilization_ratio", in.payload_eval.utilization_ratio}, {"velocity_scale", in.payload_eval.velocity_scale}, {"accel_jerk_scale", in.payload_eval.accel_jerk_scale}}.dump(2) + "\n");
        for (const auto& [src_dir, fname] : std::array<std::pair<std::filesystem::path, const char*>, 2>{{{in.data_root, "critical_safety.jsonl"}, {in.session_dir, "safety_events.jsonl"}}}) {
            if (!src_dir.empty() && std::filesystem::exists(src_dir / fname, ec) && !ec) {
                std::string b; if (!ReadFileBounded(src_dir / fname, kMaxSafetyCopyBytes, b)) return PayloadRegistryStatus::IO_ERROR;
                files.emplace_back(fname, std::move(b));
            }
        }
        std::sort(files.begin(), files.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        nlohmann::json mf = nlohmann::json::array();
        for (const auto& kv : files) {
            if (!WriteStagedBinary(bundle_dir / kv.first, kv.second)) return PayloadRegistryStatus::IO_ERROR;
            mf.push_back({{"name", kv.first}, {"size_bytes", kv.second.size()}, {"sha256", ComputeSha256Hex(kv.second.data(), kv.second.size())}});
        }
        return WriteStagedBinary(bundle_dir / "manifest.json", nlohmann::json{{"schema_version", "support-bundle-manifest/0.1"}, {"bundle_id", in.bundle_id},
            {"exported_ts_ns", in.exported_ts_ns}, {"files", std::move(mf)}}.dump(2) + "\n") ? PayloadRegistryStatus::OK : PayloadRegistryStatus::IO_ERROR;
    } catch (...) { return PayloadRegistryStatus::IO_ERROR; }
}

PayloadRegistryStatus SupportBundleExporter::VerifyBundleManifest(const std::filesystem::path& bundle_dir) {
    try {
        std::string mraw;
        if (bundle_dir.empty() || !ReadFileBounded(bundle_dir / "manifest.json", kMaxRegFileBytes, mraw) || mraw.empty()) return PayloadRegistryStatus::CORRUPT_REGISTRY;
        const auto mj = nlohmann::json::parse(mraw, nullptr, false);
        if (mj.is_discarded() || !mj.is_object() || mj.value("schema_version", "") != "support-bundle-manifest/0.1" || !mj.contains("files") || !mj["files"].is_array() || mj["files"].empty())
            return PayloadRegistryStatus::CORRUPT_REGISTRY;
        std::set<std::string> expected;
        for (const auto& fj : mj["files"]) {
            if (!fj.is_object() || !fj.contains("name") || !fj["name"].is_string() || !fj.contains("size_bytes") || !fj["size_bytes"].is_number_unsigned() || !fj.contains("sha256") || !fj["sha256"].is_string())
                return PayloadRegistryStatus::CORRUPT_REGISTRY;
            const std::string name = fj["name"].get<std::string>(), sha = fj["sha256"].get<std::string>();
            if (name.empty() || name == "manifest.json" || name.find('/') != std::string::npos || name.find('\\') != std::string::npos || name.find("..") != std::string::npos || !expected.insert(name).second)
                return PayloadRegistryStatus::CORRUPT_REGISTRY;
            std::string fbytes;
            if (!ReadFileBounded(bundle_dir / name, kMaxSafetyCopyBytes, fbytes) || fbytes.size() != fj["size_bytes"].get<std::size_t>() || ComputeSha256Hex(fbytes.data(), fbytes.size()) != sha)
                return PayloadRegistryStatus::CORRUPT_REGISTRY;
        }
        std::error_code ec; std::size_t actual_cnt = 0;
        for (std::filesystem::directory_iterator it(bundle_dir, ec), end; !ec && it != end; it.increment(ec)) {
            if (!it->is_regular_file(ec) || ec) return PayloadRegistryStatus::CORRUPT_REGISTRY;
            const std::string fn = PathUtf8(it->path().filename());
            if (fn != "manifest.json") { if (expected.find(fn) == expected.end()) return PayloadRegistryStatus::CORRUPT_REGISTRY; ++actual_cnt; }
        }
        return (!ec && actual_cnt == expected.size()) ? PayloadRegistryStatus::OK : PayloadRegistryStatus::CORRUPT_REGISTRY;
    } catch (...) { return PayloadRegistryStatus::CORRUPT_REGISTRY; }
}
}  // namespace robotcontroller::planning
