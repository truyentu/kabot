// Non-RT exclusive control mastership lease, Studio allowlist & Teaching proposal gate (KABOT-CONTROL-AUTH-U1, AI-TEACH-01-SH01, R3).
#pragma once
#include <nlohmann/json.hpp>
#include <cstdint>
#include <filesystem>
#include <string>

namespace robotcontroller::dataplane { class SessionEventLogger; }
namespace robotcontroller::jobs { class JobManager; class MotionSimRunner; }

namespace robotcontroller::ipc {
class CellSharedContext;
class WeldWorkflowCoordinator;
enum class IpcErrorCode : uint8_t;
struct IpcEnvelope;

enum class ControlAuthorityPolicyMode : uint8_t { COMPAT_LEASE_ACTIVATED = 0, STRICT_MASTERSHIP_REQUIRED = 1 };
enum class AuthorityClientKind : uint8_t {
    UNSPECIFIED_LEGACY = 0, HMI_PENDANT = 1, HMI_KUKA = 2, HMI_COBOT = 3, STUDIO_READONLY = 4, DIAGNOSTIC_READONLY = 5,
    TEACHING_PROPOSAL_ONLY = 6, LOCAL_SIL_HARNESS = 7
};
enum class AuthorityCommandClass : uint8_t {
    EMERGENCY_STOP = 0, MASTERSHIP_CONTROL = 1, READ_ONLY_STUDIO_SAFE = 2, READ_ONLY_HMI_SAFE = 3,
    STUDIO_STAGING_JOB_RECIPE = 4, STUDIO_STAGING_MODEL = 5, MUTATOR = 6, STUDIO_STAGING_PREPARE = 7
};
using AuthorityNowNsFn = uint64_t (*)() noexcept;
struct ControlAuthorityPolicy {
    ControlAuthorityPolicyMode mode = ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED;
    uint32_t default_ttl_ms = 2000u;
};

struct ControlAuthoritySnapshot {
    ControlAuthorityPolicyMode policy_mode = ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED;
    bool exclusive_mastership_enforced = false, mastership_strict_mode = false;
    bool studio_allowlist_server_enforced = true, hardware_safety_owned = true, mastership_active = false;
    std::string role_model = "DAEMON_GLOBAL_ROLE", client_id{}, client_kind{}, last_transition_reason = "none";
    uint32_t lease_ttl_ms = 0u;
    uint64_t remaining_ttl_ms = 0ULL, mastership_epoch = 0ULL, expiry_count = 0ULL, takeover_count = 0ULL;
};

struct ControlAuthorityContext {
    jobs::MotionSimRunner* runner = nullptr;
    jobs::JobManager* jobs = nullptr;
    WeldWorkflowCoordinator* weld = nullptr;
    CellSharedContext* cell_ctx = nullptr;
    dataplane::SessionEventLogger* logger = nullptr;
    std::filesystem::path fallback_tools_root{}; bool local_sil_authorized = false;
};

const char* ToString(ControlAuthorityPolicyMode mode) noexcept;
const char* ToString(AuthorityClientKind kind) noexcept;
bool IsEmergencyStopCommand(const std::string& type, const nlohmann::json& payload) noexcept;
bool IsTeachingProposalAllowedCommand(const std::string& type) noexcept;
AuthorityCommandClass ClassifyAuthorityCommand(const std::string& type, const nlohmann::json& payload) noexcept;
void ParseOptionalClientIdentity(const nlohmann::json& j, IpcEnvelope& out) noexcept;
void WipeJsonSecrets(nlohmann::json& j) noexcept;
void WipeEnvelopeSecrets(IpcEnvelope& env) noexcept;

class ControlAuthorityManager {
public:
    static constexpr uint32_t kDefaultLeaseTtlMs = 2000u, kMinLeaseTtlMs = 250u, kMaxLeaseTtlMs = 10000u;
    static constexpr const char* kStrictEnvVar = "GRC_REQUIRE_MASTERSHIP";

    ControlAuthorityManager() noexcept;
    ~ControlAuthorityManager() noexcept;
    ControlAuthorityManager(const ControlAuthorityManager&) = delete;
    ControlAuthorityManager& operator=(const ControlAuthorityManager&) = delete;

    static bool IsStrictEnvEnabled() noexcept;
    static bool GenerateCsprngTokenHex32(std::string& out_hex) noexcept;
    static bool ConstantTimeEqualsHex32(const std::string& a, const std::string& b) noexcept;

    void SetPolicy(ControlAuthorityPolicy policy) noexcept;
    ControlAuthorityPolicy Policy() const noexcept { return policy_; }
    void SetClockForTest(AuthorityNowNsFn clock_fn) noexcept { clock_fn_ = clock_fn; }
    void RevokeUnpublishedLease() noexcept;
    const char* ConsumePubBroadcastPrefix() noexcept { const char* p = pub_broadcast_prefix_; pub_broadcast_prefix_ = nullptr; return p; }

    bool CheckAndExpireLease(const ControlAuthorityContext& ctx, int64_t ts_ms, bool* out_audit_ok = nullptr) noexcept;
    bool PreCheckAndHandle(const IpcEnvelope& req, const ControlAuthorityContext& ctx, int64_t ts_ms,
                           IpcEnvelope& out_resp, IpcErrorCode& out_err);

    ControlAuthoritySnapshot Snapshot() const;
    nlohmann::json BuildCapabilitiesControlAuthorityJson(const char* current_user_role, const char* operation_mode) const;
    nlohmann::json BuildAuthorityStatePayloadJson(const char* current_user_role, const char* operation_mode) const;

private:
    void ClearLeaseFields() noexcept;
    uint64_t NowNs() const noexcept;
    ControlAuthorityPolicy policy_{};
    AuthorityNowNsFn clock_fn_ = nullptr;
    const char* pub_broadcast_prefix_ = nullptr;
    bool lease_active_ = false;
    std::string lease_token_{}, lease_client_id_{}, last_transition_reason_ = "none";
    AuthorityClientKind lease_client_kind_ = AuthorityClientKind::UNSPECIFIED_LEGACY;
    uint32_t lease_ttl_ms_ = 0u;
    uint64_t lease_acquired_ns_ = 0ULL, lease_expires_ns_ = 0ULL, lease_epoch_ = 0ULL, expiry_count_ = 0ULL, takeover_count_ = 0ULL;
};
}  // namespace robotcontroller::ipc
