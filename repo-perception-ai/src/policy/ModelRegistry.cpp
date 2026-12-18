#include "robotperception/policy/ModelRegistry.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <utility>
#include <vector>

namespace robotperception::policy {
namespace {
constexpr std::uintmax_t kMaxRegistryBytes = 262144u;
constexpr uint64_t kMaxRegistryRev = 999999999999ULL;
constexpr uint32_t kSha256K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};

inline uint32_t RotR(uint32_t x, unsigned n) noexcept { return (x >> n) | (x << (32u - n)); }
inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool IsPrintableVersion(const std::string& s) noexcept {
    if (s.empty() || s.size() > 64u) return false;
    for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu || c == '|') return false;
    return true;
}
std::string PathU8(const std::filesystem::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
bool ParseRevFilename(const std::string& name, uint64_t& out_rev) noexcept {
    constexpr std::size_t kPre = 19u, kSuf = 5u;
    if (name.size() <= kPre + kSuf || name.compare(0, kPre, "model_registry_rev_") != 0 ||
        name.compare(name.size() - kSuf, kSuf, ".json") != 0) return false;
    const std::size_t digits = name.size() - kPre - kSuf;
    if (digits == 0u || digits > 12u) return false;
    uint64_t val = 0;
    for (std::size_t i = 0; i < digits; ++i) {
        const char c = name[kPre + i];
        if (c < '0' || c > '9') return false;
        val = val * 10ULL + static_cast<uint64_t>(c - '0');
    }
    return val > 0ULL && (out_rev = val, true);
}
std::string FormatRevFilename(uint64_t rev) {
    char buf[64]{};
    std::snprintf(buf, sizeof(buf), "model_registry_rev_%06llu.json", static_cast<unsigned long long>(rev));
    return std::string(buf);
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>(); return std::isfinite(v) && (out = CleanZero(v), true);
}
bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { out = it->get<uint64_t>(); return true; }
    const int64_t v = it->get<int64_t>(); return v >= 0 && (out = static_cast<uint64_t>(v), true);
}
nlohmann::json CardToJson(const ModelCard& c) {
    return nlohmann::json{
        {"model_id", c.model_id}, {"model_version", c.model_version}, {"lane", c.lane},
        {"manifest_sha256", c.manifest_sha256}, {"validation_report_sha256", c.validation_report_sha256},
        {"safety_regression_passed", c.safety_regression_passed},
        {"holdout_rms_mm", CleanZero(c.holdout_rms_mm)}, {"holdout_intervention_rate", CleanZero(c.holdout_intervention_rate)},
        {"params", {{"inlier_threshold_mm", CleanZero(c.params.inlier_threshold_mm)}, {"min_dihedral_deg", CleanZero(c.params.min_dihedral_deg)},
                    {"min_seam_length_mm", CleanZero(c.params.min_seam_length_mm)}, {"min_plane_inliers", c.params.min_plane_inliers},
                    {"ransac_iterations", c.params.ransac_iterations}, {"rng_seed", c.params.rng_seed}}}};
}
nlohmann::json BuildRevisionBody(uint64_t rev, const ModelCard& act, bool hc, const ModelCard& can,
                                 bool hp, const ModelCard& prev, const std::string& rb) {
    return nlohmann::json{
        {"schema_version", contracts::kModelRegistrySchema}, {"revision", rev}, {"active", CardToJson(act)},
        {"canary", hc ? CardToJson(can) : nlohmann::json(nullptr)},
        {"previous", hp ? CardToJson(prev) : nlohmann::json(nullptr)}, {"last_rolled_back", rb}};
}
RegistryStatus CardFromJson(const nlohmann::json& j, ModelCard& out) {
    if (!j.is_object() || !j.contains("params") || !j["params"].is_object() ||
        !j.contains("safety_regression_passed") || !j["safety_regression_passed"].is_boolean()) return RegistryStatus::PARSE_ERROR;
    ModelCard c{}; const auto& pj = j["params"]; uint64_t min_inl = 0, iters = 0, seed = 0;
    if (!ReqStr(j, "model_id", c.model_id) || !ReqStr(j, "model_version", c.model_version) || !ReqStr(j, "lane", c.lane) ||
        !ReqStr(j, "manifest_sha256", c.manifest_sha256) || !ReqStr(j, "validation_report_sha256", c.validation_report_sha256) ||
        !ReqFinite(j, "holdout_rms_mm", c.holdout_rms_mm) || !ReqFinite(j, "holdout_intervention_rate", c.holdout_intervention_rate) ||
        !ReqFinite(pj, "inlier_threshold_mm", c.params.inlier_threshold_mm) || !ReqFinite(pj, "min_dihedral_deg", c.params.min_dihedral_deg) ||
        !ReqFinite(pj, "min_seam_length_mm", c.params.min_seam_length_mm) || !ReqU64(pj, "min_plane_inliers", min_inl) ||
        !ReqU64(pj, "ransac_iterations", iters) || !ReqU64(pj, "rng_seed", seed) || iters > 0xFFFFFFFFULL || min_inl > 65536ULL)
        return RegistryStatus::PARSE_ERROR;
    c.safety_regression_passed = j["safety_regression_passed"].get<bool>();
    c.params.min_plane_inliers = static_cast<std::size_t>(min_inl);
    c.params.ransac_iterations = static_cast<uint32_t>(iters);
    c.params.rng_seed = seed;
    if (!ValidateModelCardBounds(c)) return RegistryStatus::PARSE_ERROR;
    if (!ModelRegistry::IsValidSha256Hex(c.manifest_sha256) || c.manifest_sha256 != ComputeModelManifestSha256(c))
        return RegistryStatus::HASH_MISMATCH;
    if (!c.safety_regression_passed || !ModelRegistry::IsValidSha256Hex(c.validation_report_sha256))
        return RegistryStatus::UNVALIDATED_MODEL;
    out = std::move(c);
    return RegistryStatus::OK;
}
ModelCard MakeBaselineCard() {
    ModelCard c{};
    c.manifest_sha256 = ComputeModelManifestSha256(c);
    c.validation_report_sha256 = ComputeSha256Hex("baseline_default_0_1_0");
    c.safety_regression_passed = true; c.holdout_rms_mm = 0.15; c.holdout_intervention_rate = 0.0; c.lane = "active";
    return c;
}
}  // namespace

const char* ToString(RegistryStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_ARGUMENT", "HASH_MISMATCH", "UNVALIDATED_MODEL",
                                    "NOT_FOUND", "ALREADY_EXISTS", "IO_ERROR", "PARSE_ERROR", "UNSUPPORTED_VERSION"};
    return static_cast<unsigned>(s) < 9u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}

std::string ComputeSha256Hex(const std::string& data) {
    uint32_t h[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    std::vector<uint8_t> buf(data.begin(), data.end());
    const uint64_t bit_len = static_cast<uint64_t>(buf.size()) * 8ULL;
    buf.push_back(0x80u);
    while ((buf.size() % 64u) != 56u) buf.push_back(0x00u);
    for (int i = 7; i >= 0; --i) buf.push_back(static_cast<uint8_t>((bit_len >> (i * 8)) & 0xFFu));
    for (std::size_t off = 0; off < buf.size(); off += 64u) {
        uint32_t w[64]{};
        for (int i = 0; i < 16; ++i) {
            const std::size_t idx = off + static_cast<std::size_t>(i * 4);
            w[i] = (static_cast<uint32_t>(buf[idx]) << 24u) | (static_cast<uint32_t>(buf[idx + 1u]) << 16u) |
                   (static_cast<uint32_t>(buf[idx + 2u]) << 8u) | static_cast<uint32_t>(buf[idx + 3u]);
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = RotR(w[i - 15], 7u) ^ RotR(w[i - 15], 18u) ^ (w[i - 15] >> 3u);
            const uint32_t s1 = RotR(w[i - 2], 17u) ^ RotR(w[i - 2], 19u) ^ (w[i - 2] >> 10u);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t s1 = RotR(e, 6u) ^ RotR(e, 11u) ^ RotR(e, 25u), ch = (e & f) ^ ((~e) & g);
            const uint32_t t1 = hh + s1 + ch + kSha256K[i] + w[i];
            const uint32_t s0 = RotR(a, 2u) ^ RotR(a, 13u) ^ RotR(a, 22u), maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t t2 = s0 + maj;
            hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }
    char hex[65]{};
    for (int i = 0; i < 8; ++i) std::snprintf(hex + i * 8, 9u, "%08x", h[i]);
    return std::string(hex, 64u);
}

std::string ComputeModelManifestSha256(const ModelCard& c) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << c.model_id << '|' << c.model_version << '|' << std::fixed << std::setprecision(6)
        << CleanZero(c.params.inlier_threshold_mm) << '|' << CleanZero(c.params.min_dihedral_deg) << '|'
        << CleanZero(c.params.min_seam_length_mm) << '|' << c.params.min_plane_inliers << '|'
        << c.params.ransac_iterations << '|' << static_cast<unsigned long long>(c.params.rng_seed);
    return ComputeSha256Hex(oss.str());
}

bool ValidateModelCardBounds(const ModelCard& c) noexcept {
    return contracts::IsSafePerceptionId(c.model_id) && IsPrintableVersion(c.model_version) &&
           (c.lane == "active" || c.lane == "canary" || c.lane == "rolled_back") &&
           std::isfinite(c.params.inlier_threshold_mm) && c.params.inlier_threshold_mm >= 0.1 && c.params.inlier_threshold_mm <= 10.0 &&
           std::isfinite(c.params.min_dihedral_deg) && c.params.min_dihedral_deg >= 15.0 && c.params.min_dihedral_deg <= 80.0 &&
           std::isfinite(c.params.min_seam_length_mm) && c.params.min_seam_length_mm >= 5.0 && c.params.min_seam_length_mm <= 500.0 &&
           c.params.min_plane_inliers >= 8u && c.params.min_plane_inliers <= 4096u &&
           c.params.ransac_iterations >= 32u && c.params.ransac_iterations <= 4096u &&
           std::isfinite(c.holdout_rms_mm) && c.holdout_rms_mm >= 0.0 && c.holdout_rms_mm <= 2.0 &&
           std::isfinite(c.holdout_intervention_rate) && c.holdout_intervention_rate >= 0.0 && c.holdout_intervention_rate <= 1.0;
}

bool ModelRegistry::IsValidSha256Hex(const std::string& hex) noexcept {
    if (hex.size() != 64u) return false;
    for (unsigned char ch : hex) if (!((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f'))) return false;
    return true;
}

ModelRegistry::ModelRegistry(std::filesystem::path registry_dir)
    : registry_dir_(std::move(registry_dir)), active_(MakeBaselineCard()) {}

RegistryStatus ModelRegistry::LoadOrInitDefault() {
    loaded_ = false;
    auto init_def = [&]() {
        active_ = MakeBaselineCard(); canary_ = {}; previous_ = {}; last_rolled_back_.clear();
        has_canary_ = false; has_previous_ = false; revision_ = 0; loaded_ = true; return RegistryStatus::OK;
    };
    if (registry_dir_.empty()) return init_def();
    std::error_code ec;
    if (!std::filesystem::exists(registry_dir_, ec)) return ec ? RegistryStatus::IO_ERROR : init_def();
    if (!std::filesystem::is_directory(registry_dir_, ec) || ec) return RegistryStatus::IO_ERROR;

    uint64_t max_rev = 0; std::filesystem::path max_path; std::vector<uint64_t> seen;
    for (std::filesystem::directory_iterator it(registry_dir_, ec), end; !ec && it != end; it.increment(ec)) {
        const bool is_file = it->is_regular_file(ec);
        if (ec) return RegistryStatus::IO_ERROR;
        if (!is_file) continue;
        const std::string fn = PathU8(it->path().filename());
        if (fn.size() >= 4u && fn.compare(fn.size() - 4u, 4u, ".tmp") == 0) continue;
        uint64_t rv = 0;
        if (!ParseRevFilename(fn, rv) || std::find(seen.begin(), seen.end(), rv) != seen.end()) return RegistryStatus::PARSE_ERROR;
        seen.push_back(rv);
        if (rv > max_rev) { max_rev = rv; max_path = it->path(); }
    }
    if (ec) return RegistryStatus::IO_ERROR;
    if (max_rev == 0ULL) return init_def();
    if (const auto sz = std::filesystem::file_size(max_path, ec); ec || sz == 0u || sz > kMaxRegistryBytes) return RegistryStatus::IO_ERROR;
    std::ifstream in(max_path, std::ios::binary);
    if (!in.is_open()) return RegistryStatus::IO_ERROR;
    const auto doc = nlohmann::json::parse(in, nullptr, false);
    if (in.bad()) return RegistryStatus::IO_ERROR;
    if (doc.is_discarded() || !doc.is_object()) return RegistryStatus::PARSE_ERROR;

    std::string sv, reg_sha, last_rb; uint64_t f_rev = 0;
    if (!ReqStr(doc, "schema_version", sv)) return RegistryStatus::PARSE_ERROR;
    if (sv != contracts::kModelRegistrySchema)
        return (sv.compare(0, 15, "model-registry/") == 0) ? RegistryStatus::UNSUPPORTED_VERSION : RegistryStatus::PARSE_ERROR;
    if (!ReqU64(doc, "revision", f_rev) || f_rev != max_rev || !doc.contains("active") ||
        (doc.contains("last_rolled_back") && !ReqStr(doc, "last_rolled_back", last_rb))) return RegistryStatus::PARSE_ERROR;
    if (!ReqStr(doc, "registry_sha256", reg_sha) || !IsValidSha256Hex(reg_sha)) return RegistryStatus::HASH_MISMATCH;

    ModelCard act{}, can{}, prev{};
    if (const auto st = CardFromJson(doc["active"], act); st != RegistryStatus::OK) return st;
    if (act.lane != "active") return RegistryStatus::PARSE_ERROR;
    bool hc = false, hp = false;
    if (doc.contains("canary") && !doc["canary"].is_null()) {
        if (const auto st = CardFromJson(doc["canary"], can); st != RegistryStatus::OK) return st;
        if (can.lane != "canary" || (can.model_id == act.model_id && can.model_version == act.model_version)) return RegistryStatus::PARSE_ERROR;
        hc = true;
    }
    if (doc.contains("previous") && !doc["previous"].is_null()) {
        if (const auto st = CardFromJson(doc["previous"], prev); st != RegistryStatus::OK) return st;
        if (prev.lane != "active" && prev.lane != "rolled_back") return RegistryStatus::PARSE_ERROR;
        hp = true;
    }
    const auto expected_body = BuildRevisionBody(f_rev, act, hc, can, hp, prev, last_rb);
    if (ComputeSha256Hex(expected_body.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace)) != reg_sha)
        return RegistryStatus::HASH_MISMATCH;

    active_ = std::move(act); canary_ = std::move(can); previous_ = std::move(prev);
    last_rolled_back_ = std::move(last_rb); has_canary_ = hc; has_previous_ = hp; revision_ = max_rev; loaded_ = true;
    return RegistryStatus::OK;
}

RegistryStatus ModelRegistry::PersistRevision(ModelCard next_active, bool next_has_canary, ModelCard next_canary,
                                              bool next_has_prev, ModelCard next_prev, std::string rolled_back_id) {
    uint64_t rev = revision_ + 1ULL;
    if (!registry_dir_.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(registry_dir_, ec);
        if (ec || !std::filesystem::is_directory(registry_dir_, ec)) return RegistryStatus::IO_ERROR;
        std::filesystem::path fp, tp;
        for (unsigned s = 0; s <= 1024u; ++s, ++rev) {
            if (rev == 0ULL || rev > kMaxRegistryRev) return RegistryStatus::IO_ERROR;
            fp = registry_dir_ / FormatRevFilename(rev); tp = fp; tp += ".tmp";
            const bool fe = std::filesystem::exists(fp, ec); if (ec) return RegistryStatus::IO_ERROR;
            const bool te = std::filesystem::exists(tp, ec); if (ec) return RegistryStatus::IO_ERROR;
            if (!fe && !te) break;
            if (s == 1024u) return RegistryStatus::IO_ERROR;
        }
        auto doc = BuildRevisionBody(rev, next_active, next_has_canary, next_canary, next_has_prev, next_prev, rolled_back_id);
        doc["registry_sha256"] = ComputeSha256Hex(doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace));
        {
            std::ofstream out(tp, std::ios::binary | std::ios::trunc);
            if (!out.is_open()) return RegistryStatus::IO_ERROR;
            out << doc.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) << '\n';
            out.flush();
            if (!out.good()) return RegistryStatus::IO_ERROR;
        }
        std::filesystem::rename(tp, fp, ec);
        if (ec) return RegistryStatus::IO_ERROR;
    }
    active_ = std::move(next_active); canary_ = std::move(next_canary); previous_ = std::move(next_prev);
    has_canary_ = next_has_canary; has_previous_ = next_has_prev;
    last_rolled_back_ = std::move(rolled_back_id); revision_ = rev; loaded_ = true;
    return RegistryStatus::OK;
}

RegistryStatus ModelRegistry::RegisterCanary(const ModelCard& candidate) {
    if (!loaded_) { if (const auto st = LoadOrInitDefault(); st != RegistryStatus::OK) return st; }
    ModelCard cand = candidate; cand.lane = "canary";
    if (!ValidateModelCardBounds(cand)) return RegistryStatus::INVALID_ARGUMENT;
    if (!cand.safety_regression_passed || !IsValidSha256Hex(cand.validation_report_sha256)) return RegistryStatus::UNVALIDATED_MODEL;
    if (!IsValidSha256Hex(cand.manifest_sha256) || cand.manifest_sha256 != ComputeModelManifestSha256(cand)) return RegistryStatus::HASH_MISMATCH;
    if (cand.model_id == active_.model_id && cand.model_version == active_.model_version) return RegistryStatus::ALREADY_EXISTS;
    return PersistRevision(active_, true, cand, has_previous_, previous_, last_rolled_back_);
}

RegistryStatus ModelRegistry::PromoteCanary(double max_holdout_rms_mm, double max_intervention_rate) {
    if (!loaded_) { if (const auto st = LoadOrInitDefault(); st != RegistryStatus::OK) return st; }
    if (!std::isfinite(max_holdout_rms_mm) || max_holdout_rms_mm <= 0.0 ||
        !std::isfinite(max_intervention_rate) || max_intervention_rate < 0.0 || max_intervention_rate > 1.0)
        return RegistryStatus::INVALID_ARGUMENT;
    if (!has_canary_) return RegistryStatus::NOT_FOUND;
    if (!IsValidSha256Hex(canary_.manifest_sha256) || canary_.manifest_sha256 != ComputeModelManifestSha256(canary_)) return RegistryStatus::HASH_MISMATCH;
    if (!canary_.safety_regression_passed || !IsValidSha256Hex(canary_.validation_report_sha256) ||
        canary_.holdout_rms_mm > max_holdout_rms_mm || canary_.holdout_intervention_rate > max_intervention_rate)
        return RegistryStatus::UNVALIDATED_MODEL;
    ModelCard next_act = canary_; next_act.lane = "active";
    return PersistRevision(next_act, false, ModelCard{}, true, active_, last_rolled_back_);
}

RegistryStatus ModelRegistry::RollbackToPrevious() {
    if (!loaded_) { if (const auto st = LoadOrInitDefault(); st != RegistryStatus::OK) return st; }
    if (!has_previous_) return RegistryStatus::NOT_FOUND;
    if (!IsValidSha256Hex(previous_.manifest_sha256) || previous_.manifest_sha256 != ComputeModelManifestSha256(previous_)) return RegistryStatus::HASH_MISMATCH;
    if (!previous_.safety_regression_passed || !IsValidSha256Hex(previous_.validation_report_sha256)) return RegistryStatus::UNVALIDATED_MODEL;
    ModelCard next_act = previous_; next_act.lane = "active";
    const bool keep_can = has_canary_ && !(canary_.model_id == next_act.model_id && canary_.model_version == next_act.model_version);
    const std::string rb = active_.model_id + "@" + active_.model_version;
    return PersistRevision(next_act, keep_can, keep_can ? canary_ : ModelCard{}, false, ModelCard{}, rb);
}
}  // namespace robotperception::policy
