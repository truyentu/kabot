#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include <nlohmann/json.hpp>
#include <cstdlib>
#include <cstring>
#include <fstream>

namespace robotcontroller::ipc {
namespace {

constexpr std::array<uint32_t, 64> kSha256K{
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};

constexpr uint32_t RotR32(uint32_t x, uint32_t n) noexcept { return (x >> n) | (x << (32u - n)); }
void SecureZero(void* ptr, std::size_t n) noexcept {
    volatile uint8_t* p = static_cast<volatile uint8_t*>(ptr);
    for (std::size_t i = 0; i < n; ++i) p[i] = 0u;
}
template <typename T>
struct ZeroGuard { T& obj; ~ZeroGuard() noexcept { SecureZero(&obj, sizeof(obj)); } };

struct Sha256Ctx {
    uint32_t h[8]{}; uint64_t total_bytes = 0; uint8_t buf[64]{}; std::size_t buf_len = 0;
    void Init() noexcept {
        h[0] = 0x6a09e667u; h[1] = 0xbb67ae85u; h[2] = 0x3c6ef372u; h[3] = 0xa54ff53au;
        h[4] = 0x510e527fu; h[5] = 0x9b05688cu; h[6] = 0x1f83d9abu; h[7] = 0x5be0cd19u;
        total_bytes = 0; buf_len = 0;
    }
    void Compress(const uint8_t blk[64]) noexcept {
        uint32_t w[64]{};
        for (int i = 0; i < 16; ++i)
            w[i] = (static_cast<uint32_t>(blk[4 * i]) << 24) | (static_cast<uint32_t>(blk[4 * i + 1]) << 16) |
                   (static_cast<uint32_t>(blk[4 * i + 2]) << 8) | static_cast<uint32_t>(blk[4 * i + 3]);
        for (int i = 16; i < 64; ++i)
            w[i] = w[i - 16] + (RotR32(w[i - 15], 7) ^ RotR32(w[i - 15], 18) ^ (w[i - 15] >> 3)) +
                   w[i - 7] + (RotR32(w[i - 2], 17) ^ RotR32(w[i - 2], 19) ^ (w[i - 2] >> 10));
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t t1 = hh + (RotR32(e, 6) ^ RotR32(e, 11) ^ RotR32(e, 25)) +
                                ((e & f) ^ ((~e) & g)) + kSha256K[static_cast<std::size_t>(i)] + w[i];
            const uint32_t t2 = (RotR32(a, 2) ^ RotR32(a, 13) ^ RotR32(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
            hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
        SecureZero(w, sizeof(w));
    }
    void Update(const uint8_t* data, std::size_t len) noexcept {
        if (data == nullptr || len == 0u) return;
        total_bytes += static_cast<uint64_t>(len); std::size_t off = 0u;
        if (buf_len > 0u) {
            const std::size_t take = (len < (64u - buf_len)) ? len : (64u - buf_len);
            std::memcpy(buf + buf_len, data, take); buf_len += take; off += take;
            if (buf_len == 64u) { Compress(buf); buf_len = 0u; }
        }
        while (off + 64u <= len) { Compress(data + off); off += 64u; }
        if (off < len) { buf_len = len - off; std::memcpy(buf, data + off, buf_len); }
    }
    void Final(uint8_t out[32]) noexcept {
        const uint64_t bits = total_bytes * 8ULL; uint8_t pad[128]{};
        const std::size_t pad_len = (buf_len < 56u) ? (56u - buf_len) : (120u - buf_len);
        pad[0] = 0x80u;
        for (int i = 0; i < 8; ++i) pad[pad_len + static_cast<std::size_t>(i)] = static_cast<uint8_t>((bits >> (56 - 8 * i)) & 0xFFu);
        Update(pad, pad_len + 8u);
        for (int i = 0; i < 8; ++i) {
            out[4 * i] = static_cast<uint8_t>((h[i] >> 24) & 0xFFu); out[4 * i + 1] = static_cast<uint8_t>((h[i] >> 16) & 0xFFu);
            out[4 * i + 2] = static_cast<uint8_t>((h[i] >> 8) & 0xFFu); out[4 * i + 3] = static_cast<uint8_t>(h[i] & 0xFFu);
        }
    }
};

struct StoredRoleDigest {
    uint32_t iterations = RoleAuthStore::kMinIterations;
    std::array<uint8_t, RoleAuthStore::kMaxSaltBytes> salt{};
    std::size_t salt_len = 0u;
    std::array<uint8_t, 32> hash{};
};

// Salted PBKDF2-HMAC-SHA256 digests (100,000 iterations) for simulation-default fallback only; zero plaintext.
constexpr std::array<uint8_t, 16> kSimExpertSalt{
    0x7bu, 0x4fu, 0x91u, 0xe2u, 0x08u, 0xa3u, 0xc6u, 0x5du, 0x19u, 0xe4u, 0xb8u, 0x02u, 0xfau, 0x73u, 0xd5u, 0x1cu};
constexpr std::array<uint8_t, 32> kSimExpertHash{
    0x56u, 0x65u, 0xf5u, 0x25u, 0x07u, 0x44u, 0xbeu, 0xfbu, 0xfbu, 0xdcu, 0x8au, 0x8au, 0x83u, 0x47u, 0x1eu, 0x84u,
    0x05u, 0x39u, 0xadu, 0x77u, 0xefu, 0x79u, 0x41u, 0xccu, 0x1au, 0xa6u, 0x52u, 0xb4u, 0x40u, 0xc4u, 0x3eu, 0xb3u};
constexpr std::array<uint8_t, 16> kSimAdminSalt{
    0xc4u, 0x9au, 0x0eu, 0x61u, 0xd3u, 0x72u, 0x8fu, 0x5bu, 0x20u, 0xe9u, 0x4cu, 0x81u, 0xa6u, 0x3du, 0x7fu, 0x04u};
constexpr std::array<uint8_t, 32> kSimAdminHash{
    0x9bu, 0x9au, 0x85u, 0x17u, 0xdeu, 0xc9u, 0x31u, 0xc4u, 0x82u, 0x8eu, 0xb0u, 0xdcu, 0xd4u, 0x6bu, 0x00u, 0x09u,
    0x25u, 0x2cu, 0x25u, 0x1bu, 0x10u, 0x85u, 0x58u, 0xe7u, 0x02u, 0x2au, 0x90u, 0xb5u, 0xeau, 0x06u, 0x31u, 0xddu};

bool IsStrictEnvEnabled() noexcept {
#ifdef _WIN32
    char* buf = nullptr; std::size_t len = 0u;
    const errno_t rc = _dupenv_s(&buf, &len, RoleAuthStore::kStrictEnvVar);
    if (rc != 0) { std::free(buf); return true; }
    if (buf == nullptr) return false;
    const bool on = (buf[0] != '\0' && !(buf[0] == '0' && buf[1] == '\0'));
    std::free(buf); return on;
#else
    const char* val = std::getenv(RoleAuthStore::kStrictEnvVar);
    return val != nullptr && val[0] != '\0' && !(val[0] == '0' && val[1] == '\0');
#endif
}
int HexNibble(char c) noexcept {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    return (c >= 'A' && c <= 'F') ? (10 + (c - 'A')) : -1;
}
bool HasIllegalWindowsColon(const std::string& p) noexcept {
    for (std::size_t i = 0; i < p.size(); ++i) {
        if (p[i] != ':') continue;
        const bool ok_drive = (i == 1u && ((p[0] >= 'A' && p[0] <= 'Z') || (p[0] >= 'a' && p[0] <= 'z')) &&
                               p.size() >= 3u && (p[2] == '\\' || p[2] == '/'));
        if (!ok_drive) return true;
    }
    return false;
}
enum class ConfigReadState : uint8_t { ABSENT = 0, LOADED = 1, CORRUPT = 2 };
ConfigReadState ReadConfigFileStrict(const std::filesystem::path& tools_root, std::string& out_raw) noexcept {
    try {
        out_raw.clear();
        if (tools_root.empty()) return ConfigReadState::CORRUPT;
        const std::string raw_root = tools_root.u8string();
        const bool is_unc = raw_root.size() >= 2u && (raw_root[0] == '\\' || raw_root[0] == '/') && (raw_root[1] == '\\' || raw_root[1] == '/');
        if (is_unc || raw_root.find('\0') != std::string::npos || HasIllegalWindowsColon(raw_root)) return ConfigReadState::CORRUPT;
        for (const auto& part : tools_root) if (part == "..") return ConfigReadState::CORRUPT;
        std::filesystem::path norm = (tools_root / RoleAuthStore::kConfigSubdir).lexically_normal();
        while (norm.has_relative_path() && norm.filename().empty()) norm = norm.parent_path();
        if (norm.empty()) return ConfigReadState::CORRUPT;
        std::filesystem::path cur;
        for (const auto& part : norm) {
            cur /= part;
            if (!cur.has_relative_path() || part == ".") continue;
            std::error_code ec; const auto st = std::filesystem::symlink_status(cur, ec);
            if (st.type() == std::filesystem::file_type::not_found) return ConfigReadState::ABSENT;
            if (ec || st.type() != std::filesystem::file_type::directory) return ConfigReadState::CORRUPT;
        }
        const auto cfg_path = norm / RoleAuthStore::kConfigFileName;
        std::error_code ec; const auto fst = std::filesystem::symlink_status(cfg_path, ec);
        if (fst.type() == std::filesystem::file_type::not_found) return ConfigReadState::ABSENT;
        if (ec || fst.type() != std::filesystem::file_type::regular) return ConfigReadState::CORRUPT;
        const uintmax_t fsz = std::filesystem::file_size(cfg_path, ec);
        if (ec || fsz == 0u || fsz > RoleAuthStore::kMaxConfigBytes) return ConfigReadState::CORRUPT;
        std::ifstream in(cfg_path, std::ios::binary);
        if (!in.is_open()) return ConfigReadState::CORRUPT;
        out_raw.resize(static_cast<std::size_t>(fsz));
        in.read(out_raw.data(), static_cast<std::streamsize>(fsz));
        char extra = '\0';
        const bool read_ok = in.good() && static_cast<uintmax_t>(in.gcount()) == fsz && !in.get(extra) && in.eof() && !in.bad();
        const bool has_bom = out_raw.size() >= 3u && static_cast<uint8_t>(out_raw[0]) == 0xEFu &&
                             static_cast<uint8_t>(out_raw[1]) == 0xBBu && static_cast<uint8_t>(out_raw[2]) == 0xBFu;
        if (!read_ok || has_bom || out_raw.find('\0') != std::string::npos) { RoleAuthStore::WipeString(out_raw); return ConfigReadState::CORRUPT; }
        return ConfigReadState::LOADED;
    } catch (...) { RoleAuthStore::WipeString(out_raw); return ConfigReadState::CORRUPT; }
}
bool ParseRoleEntry(const nlohmann::json& j, StoredRoleDigest& out) noexcept {
    if (!j.is_object() || j.size() != 4u) return false;
    const auto it_alg = j.find("algorithm"), it_it = j.find("iterations"), it_sl = j.find("salt_hex"), it_hs = j.find("hash_hex");
    if (it_alg == j.end() || it_it == j.end() || it_sl == j.end() || it_hs == j.end()) return false;
    if (!it_alg->is_string() || it_alg->get_ref<const std::string&>() != RoleAuthStore::kAlgorithmName) return false;
    if (!it_it->is_number_unsigned() || it_it->is_boolean() || !it_sl->is_string() || !it_hs->is_string()) return false;
    const uint64_t iters = it_it->get<uint64_t>();
    if (iters < RoleAuthStore::kMinIterations || iters > RoleAuthStore::kMaxIterations) return false;
    std::size_t slen = 0u, hlen = 0u;
    if (!RoleAuthStore::HexDecode(it_sl->get_ref<const std::string&>(), out.salt.data(), out.salt.size(), slen) ||
        slen < RoleAuthStore::kMinSaltBytes || slen > RoleAuthStore::kMaxSaltBytes) return false;
    if (!RoleAuthStore::HexDecode(it_hs->get_ref<const std::string&>(), out.hash.data(), out.hash.size(), hlen) || hlen != 32u) return false;
    out.iterations = static_cast<uint32_t>(iters); out.salt_len = slen; return true;
}
bool ParseAuthConfigJson(const std::string& raw, StoredRoleDigest& out_expert, StoredRoleDigest& out_admin) noexcept {
    try {
        const auto j = nlohmann::json::parse(raw, nullptr, false);
        if (j.is_discarded() || !j.is_object()) return false;
        for (auto it = j.begin(); it != j.end(); ++it)
            if (it.key() != "schema_version" && it.key() != "roles" && it.key() != "require_configured_auth") return false;
        if (const auto it_req = j.find("require_configured_auth"); it_req != j.end() && !it_req->is_boolean()) return false;
        const auto it_sv = j.find("schema_version"), it_roles = j.find("roles");
        if (it_sv == j.end() || !it_sv->is_string() || it_sv->get_ref<const std::string&>() != RoleAuthStore::kConfigSchemaVersion) return false;
        if (it_roles == j.end() || !it_roles->is_object() || it_roles->size() != 2u) return false;
        const auto it_exp = it_roles->find("EXPERT"), it_adm = it_roles->find("ADMIN");
        if (it_exp == it_roles->end() || it_adm == it_roles->end() || !ParseRoleEntry(*it_exp, out_expert) || !ParseRoleEntry(*it_adm, out_admin)) return false;
        return !(out_expert.salt_len == out_admin.salt_len && std::memcmp(out_expert.salt.data(), out_admin.salt.data(), out_expert.salt_len) == 0);
    } catch (...) { return false; }
}

}  // namespace

const char* ToString(RoleAuthStatus status) noexcept {
    static constexpr const char* k[] = {"OK", "INVALID_CREDENTIALS", "CONFIG_REQUIRED_MISSING", "CONFIG_CORRUPT"};
    return static_cast<unsigned>(status) < 4u ? k[static_cast<unsigned>(status)] : "CONFIG_CORRUPT";
}
const char* ToString(RoleAuthSource source) noexcept {
    static constexpr const char* k[] = {"none", "sim_default", "configured"};
    return static_cast<unsigned>(source) < 3u ? k[static_cast<unsigned>(source)] : "none";
}
bool RoleAuthStore::ConstantTimeEquals32(const std::array<uint8_t, 32>& a, const std::array<uint8_t, 32>& b) noexcept {
    volatile uint8_t diff = 0u;
    for (std::size_t i = 0; i < 32u; ++i) diff = static_cast<uint8_t>(diff | static_cast<uint8_t>(a[i] ^ b[i]));
    return diff == 0u;
}
std::string RoleAuthStore::HexEncode(const uint8_t* data, std::size_t len) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out; if (data == nullptr || len == 0u || len > (static_cast<std::size_t>(-1) / 2u)) return out;
    out.resize(len * 2u);
    for (std::size_t i = 0; i < len; ++i) { out[2u * i] = kHex[(data[i] >> 4u) & 0x0Fu]; out[2u * i + 1u] = kHex[data[i] & 0x0Fu]; }
    return out;
}
bool RoleAuthStore::HexDecode(const std::string& hex, uint8_t* out, std::size_t max_len, std::size_t& out_len) noexcept {
    out_len = 0u; if (out == nullptr || (hex.size() & 1u) != 0u || (hex.size() / 2u) > max_len) return false;
    const std::size_t n = hex.size() / 2u;
    for (std::size_t i = 0; i < n; ++i) {
        const int hi = HexNibble(hex[2u * i]), lo = HexNibble(hex[2u * i + 1u]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    out_len = n; return true;
}
void RoleAuthStore::WipeString(std::string& s) noexcept {
    if (!s.empty()) SecureZero(s.data(), s.size());
    s.clear();
}
bool RoleAuthStore::DerivePbkdf2HmacSha256(const uint8_t* passcode, std::size_t passcode_len,
                                           const uint8_t* salt, std::size_t salt_len,
                                           uint32_t iterations, std::array<uint8_t, 32>& out_dk) noexcept {
    out_dk.fill(0u);
    if (iterations == 0u || (passcode_len > 0u && passcode == nullptr) || (salt_len > 0u && salt == nullptr)) return false;
    struct Scratch { uint8_t k_block[64]{}, ipad[64]{}, opad[64]{}, tmp[32]{}, u[32]{}; Sha256Ctx inner_base{}, outer_base{}, ictx{}, octx{}; } sc{};
    ZeroGuard<Scratch> guard{sc};
    if (passcode_len > 64u) { sc.ictx.Init(); sc.ictx.Update(passcode, passcode_len); sc.ictx.Final(sc.k_block); }
    else if (passcode_len > 0u) std::memcpy(sc.k_block, passcode, passcode_len);
    for (std::size_t i = 0; i < 64u; ++i) { sc.ipad[i] = static_cast<uint8_t>(sc.k_block[i] ^ 0x36u); sc.opad[i] = static_cast<uint8_t>(sc.k_block[i] ^ 0x5cu); }
    sc.inner_base.Init(); sc.inner_base.Update(sc.ipad, 64u);
    sc.outer_base.Init(); sc.outer_base.Update(sc.opad, 64u);
    const uint8_t blk_idx[4]{0x00u, 0x00u, 0x00u, 0x01u};
    sc.ictx = sc.inner_base; sc.ictx.Update(salt, salt_len); sc.ictx.Update(blk_idx, 4u); sc.ictx.Final(sc.tmp);
    sc.octx = sc.outer_base; sc.octx.Update(sc.tmp, 32u); sc.octx.Final(sc.u);
    std::memcpy(out_dk.data(), sc.u, 32u);
    for (uint32_t c = 1u; c < iterations; ++c) {
        sc.ictx = sc.inner_base; sc.ictx.Update(sc.u, 32u); sc.ictx.Final(sc.tmp);
        sc.octx = sc.outer_base; sc.octx.Update(sc.tmp, 32u); sc.octx.Final(sc.u);
        for (std::size_t j = 0; j < 32u; ++j) out_dk[j] = static_cast<uint8_t>(out_dk[j] ^ sc.u[j]);
    }
    return true;
}
RoleAuthStatus RoleAuthStore::VerifyRolePasscode(const std::filesystem::path& tools_root, AuthRole role,
                                                 const std::string& passcode, RoleAuthSource& out_source) const noexcept {
    out_source = RoleAuthSource::NONE;
    if (role != AuthRole::EXPERT && role != AuthRole::ADMIN) return RoleAuthStatus::INVALID_CREDENTIALS;
    std::string raw; struct RawWiper { std::string& s; ~RawWiper() noexcept { WipeString(s); } } raw_wipe{raw};
    const ConfigReadState state = ReadConfigFileStrict(tools_root, raw);
    StoredRoleDigest target{}; ZeroGuard<StoredRoleDigest> target_guard{target};
    RoleAuthSource src = RoleAuthSource::NONE;
    if (state == ConfigReadState::CORRUPT) return RoleAuthStatus::CONFIG_CORRUPT;
    if (state == ConfigReadState::LOADED) {
        StoredRoleDigest exp_d{}, adm_d{}; ZeroGuard<StoredRoleDigest> eg{exp_d}, ag{adm_d};
        if (!ParseAuthConfigJson(raw, exp_d, adm_d)) return RoleAuthStatus::CONFIG_CORRUPT;
        target = (role == AuthRole::EXPERT) ? exp_d : adm_d; src = RoleAuthSource::CONFIGURED;
    } else {
        if (require_configured_ || IsStrictEnvEnabled()) return RoleAuthStatus::CONFIG_REQUIRED_MISSING;
        target.iterations = kMinIterations; target.salt_len = 16u;
        const auto& ss = (role == AuthRole::EXPERT) ? kSimExpertSalt : kSimAdminSalt;
        std::memcpy(target.salt.data(), ss.data(), 16u);
        target.hash = (role == AuthRole::EXPERT) ? kSimExpertHash : kSimAdminHash;
        src = RoleAuthSource::SIM_DEFAULT;
    }
    if (passcode.empty() || passcode.size() > kMaxPasscodeBytes || passcode.find('\0') != std::string::npos) return RoleAuthStatus::INVALID_CREDENTIALS;
    std::array<uint8_t, 32> derived{}; ZeroGuard<std::array<uint8_t, 32>> dk_guard{derived};
    const bool ok = DerivePbkdf2HmacSha256(reinterpret_cast<const uint8_t*>(passcode.data()), passcode.size(),
                                           target.salt.data(), target.salt_len, target.iterations, derived) &&
                    ConstantTimeEquals32(derived, target.hash);
    if (!ok) return RoleAuthStatus::INVALID_CREDENTIALS;
    out_source = src; return RoleAuthStatus::OK;
}
}  // namespace robotcontroller::ipc
