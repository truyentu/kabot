// Non-RT salted PBKDF2-HMAC-SHA256 role credential store (B21-DEBT-01 #3b).
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>

namespace robotcontroller::ipc {

enum class AuthRole : uint8_t { EXPERT = 1, ADMIN = 2 };

enum class RoleAuthStatus : uint8_t {
    OK = 0,
    INVALID_CREDENTIALS = 1,
    CONFIG_REQUIRED_MISSING = 2,
    CONFIG_CORRUPT = 3,
};

enum class RoleAuthSource : uint8_t {
    NONE = 0,
    SIM_DEFAULT = 1,
    CONFIGURED = 2,
};

const char* ToString(RoleAuthStatus status) noexcept;
const char* ToString(RoleAuthSource source) noexcept;

class RoleAuthStore {
public:
    static constexpr const char* kConfigSchemaVersion = "role-auth-config/1.0";
    static constexpr const char* kAlgorithmName = "pbkdf2-hmac-sha256";
    static constexpr const char* kConfigSubdir = "auth";
    static constexpr const char* kConfigFileName = "auth_roles.json";
    static constexpr const char* kStrictEnvVar = "GRC_REQUIRE_AUTH_CONFIG";
    static constexpr uint32_t kMinIterations = 100000u;
    static constexpr uint32_t kMaxIterations = 2000000u;
    static constexpr std::size_t kMinSaltBytes = 16u;
    static constexpr std::size_t kMaxSaltBytes = 64u;
    static constexpr std::size_t kMaxPasscodeBytes = 256u;
    static constexpr std::size_t kMaxConfigBytes = 65536u;

    void SetRequireConfiguredAuth(bool require_configured) noexcept { require_configured_ = require_configured; }
    bool RequireConfiguredAuth() const noexcept { return require_configured_; }

    RoleAuthStatus VerifyRolePasscode(const std::filesystem::path& tools_root, AuthRole role,
                                      const std::string& passcode, RoleAuthSource& out_source) const noexcept;

    static bool DerivePbkdf2HmacSha256(const uint8_t* passcode, std::size_t passcode_len,
                                       const uint8_t* salt, std::size_t salt_len,
                                       uint32_t iterations, std::array<uint8_t, 32>& out_dk) noexcept;
    static bool ConstantTimeEquals32(const std::array<uint8_t, 32>& a,
                                     const std::array<uint8_t, 32>& b) noexcept;
    static std::string HexEncode(const uint8_t* data, std::size_t len);
    static bool HexDecode(const std::string& hex, uint8_t* out, std::size_t max_len, std::size_t& out_len) noexcept;
    static void WipeString(std::string& s) noexcept;

private:
    bool require_configured_ = false;
};

}  // namespace robotcontroller::ipc
