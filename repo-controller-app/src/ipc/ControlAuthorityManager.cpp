#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include "robotcontroller/ipc/Wave8CellOpsCoordinator.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <array>
#include <cerrno>
#include <cstdlib>
#include <limits>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <bcrypt.h>
#pragma comment(lib, "bcrypt.lib")
#else
#include <fcntl.h>
#include <unistd.h>
#endif

namespace robotcontroller::ipc {
namespace {
constexpr uint64_t kNsPerMs = 1000000ULL;
struct StrWiper { std::string& s; ~StrWiper() noexcept { RoleAuthStore::WipeString(s); } };

bool IsPrintableAscii(const std::string& s, std::size_t max_len) noexcept {
    if (s.empty() || s.size() > max_len) return false;
    for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu) return false;
    return true;
}
bool StartsWithStudioPrefix(const std::string& cid) noexcept {
    if (cid.size() < 7u) return false;
    static constexpr const char kRef[] = "studio-";
    for (std::size_t i = 0; i < 7u; ++i) {
        char c = cid[i];
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + 32);
        if (c != kRef[i]) return false;
    }
    return true;
}
constexpr std::array<const char*, 8u> kClientKindNames{"UNSPECIFIED_LEGACY", "HMI_PENDANT", "HMI_KUKA",
    "HMI_COBOT", "STUDIO_READONLY", "DIAGNOSTIC_READONLY", "TEACHING_PROPOSAL_ONLY", "LOCAL_SIL_HARNESS"};
bool ParseClientKindStr(const std::string& s, AuthorityClientKind& out) noexcept {
    if (s.empty()) { out = AuthorityClientKind::UNSPECIFIED_LEGACY; return true; }
    for (std::size_t i = 1u; i < kClientKindNames.size(); ++i)
        if (s == kClientKindNames[i]) { out = static_cast<AuthorityClientKind>(i); return true; }
    return false;
}
bool IsActiveJobState(jobs::JobState s) noexcept {
    return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING ||
           s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING;
}
bool IsStudioSafeReadOnly(const std::string& t) noexcept {
    static constexpr const char* kList[] = {
        "PING", "HELLO", "GET_CONTROLLER_CAPABILITIES", "GET_CONTROL_AUTHORITY_STATE", "GET_STATUS",
        "GET_JOINT_POSITIONS", "GET_ROBOT_CATALOG", "GET_ACTIVE_ROBOT", "GET_TOOL_LIST", "GET_STAGED_WELD_JOB",
        "GET_ACTIVE_CELL_SNAPSHOT", "QUERY_STAGE_RECEIPT", "GET_STAGE_RECEIPT",
        "QUERY_EXECUTION_RECEIPT", "GET_EXECUTION_RECEIPT", "QUERY_CALIBRATION_RECEIPT"
    };
    for (const char* x : kList) if (t == x) return true;
    return false;
}
bool IsHmiSafeReadOnly(const std::string& t) noexcept {
    static constexpr const char* kList[] = {
        "GET_IO_STATE", "GET_WELD_STATE", "GET_EXTERNAL_AXES", "GET_CALIBRATION_STATE", "GET_HAND_EYE_STATE",
        "GET_SCAN_STATE", "GET_SEAM_TRACKING_STATE", "GET_WORKCELL_6D_STATE", "GET_MULTISEAM_CAD_ZONE_STATE",
        "GET_WAVE7_CELL_SPLINE_STATE", "GET_WAVE8_CELL_OPS_STATE", "GET_WORKSPACE_ZONES", "GET_DATAPLANE_STATE",
        "GET_RT_QUALIFICATION_SNAPSHOT", "GET_BACKWARD_TRACE_STATE", "GET_CALLER_STACK", "GET_INTERRUPT_TABLE",
        "GET_DIGITAL_IO_BANK", "GET_SKILL_TEMPLATE_STATE", "GET_VLA_STREAM_STATE", "GET_MODEL_REGISTRY",
        "QUERY_LOGBOOK", "PROGRAM_CATALOG_LIST", "PROGRAM_SOURCE_GET", "WELD_RECIPE_CATALOG_LIST",
        "WELD_RECIPE_CATALOG_GET", "WELD_WEAVE_CATALOG_LIST", "WELD_WEAVE_CATALOG_GET"
    };
    for (const char* x : kList) if (t == x) return true;
    return false;
}
uint64_t SaturatingAddNs(uint64_t base_ns, uint32_t ttl_ms) noexcept {
    const uint64_t d = static_cast<uint64_t>(ttl_ms) * kNsPerMs;
    return (base_ns > std::numeric_limits<uint64_t>::max() - d) ? std::numeric_limits<uint64_t>::max() : (base_ns + d);
}
bool ParseOptionalTtlMs(const nlohmann::json& p, uint32_t def_ttl, uint32_t& out_ttl) noexcept {
    const auto it = p.find("lease_ttl_ms");
    if (it == p.end()) { out_ttl = def_ttl; return true; }
    if (!it->is_number_integer()) return false;
    if (it->is_number_unsigned()) {
        const uint64_t v = it->get<uint64_t>();
        return v >= ControlAuthorityManager::kMinLeaseTtlMs && v <= ControlAuthorityManager::kMaxLeaseTtlMs && (out_ttl = static_cast<uint32_t>(v), true);
    }
    const int64_t v = it->get<int64_t>();
    return v >= static_cast<int64_t>(ControlAuthorityManager::kMinLeaseTtlMs) &&
           v <= static_cast<int64_t>(ControlAuthorityManager::kMaxLeaseTtlMs) && (out_ttl = static_cast<uint32_t>(v), true);
}
void CutMotionAndResetRole(const ControlAuthorityContext& ctx, const char* reason, int64_t ts_ms) noexcept {
    try {
        if (ctx.runner != nullptr) ctx.runner->SetDeadmanHeld(false);
        if (ctx.cell_ctx != nullptr) {
            if (auto* w8 = ctx.cell_ctx->Wave8(); w8 != nullptr) w8->CancelActiveSkill(false);
            ctx.cell_ctx->CutCellMotion(reason, ts_ms);
            if (auto* nw = ctx.cell_ctx->NabotWeldMod(); nw != nullptr) {
                IpcEnvelope rst{kIpcSchemaV11, "AUTH_SWITCH_USER_ROLE", "ctrl-auth-role-reset", ts_ms, {{"role", "OPERATOR"}, {"passcode", ""}}};
                IpcEnvelope dummy{}; IpcErrorCode derr = IpcErrorCode::NONE;
                (void)nw->TryInterceptCommand(rst, "", ts_ms, dummy, derr);
            }
        } else {
            if (ctx.weld != nullptr) (void)ctx.weld->OnPostCommandAccepted("STOP_JOB", nlohmann::json::object(), ts_ms);
            if (ctx.jobs != nullptr && IsActiveJobState(ctx.jobs->State())) (void)ctx.jobs->StopJob(reason);
            if (ctx.runner != nullptr && ctx.runner->IsConfigured()) (void)ctx.runner->RequestHoldStop(reason);
        }
    } catch (...) {}
}
bool AuditAuthorityEvent(const ControlAuthorityContext& ctx, const char* cmd, const std::string& cid,
                         const char* outcome, const std::string& detail) noexcept {
    try {
        return (ctx.logger == nullptr || !ctx.logger->IsOpen()) ||
               (ctx.logger->LogUiEvent({0, "control_authority", cmd, cid, outcome, detail}) == dataplane::LogStatus::OK);
    } catch (...) { return false; }
}
IpcErrorCode CheckCellIdleForStudioStaging(const ControlAuthorityContext& ctx) noexcept {
    try {
        if (ctx.runner != nullptr && ctx.runner->IsConfigured()) {
            const auto rs = ctx.runner->State();
            if (rs == jobs::RunnerState::FAULT_LATCHED) return IpcErrorCode::FAULT_LATCHED;
            if (rs != jobs::RunnerState::IDLE) return IpcErrorCode::BUSY;
        }
        if (ctx.jobs != nullptr && IsActiveJobState(ctx.jobs->State())) return IpcErrorCode::BUSY;
        if (ctx.weld != nullptr) {
            const auto ws = ctx.weld->ProcessController().State();
            if (ws == welding::WeldState::FAULT_LATCHED) return IpcErrorCode::FAULT_LATCHED;
            if (ws != welding::WeldState::IDLE) return IpcErrorCode::BUSY;
        }
        if (ctx.cell_ctx != nullptr) {
            const auto osn = ctx.cell_ctx->Orchestrator().Snapshot();
            if (osn.state == exec::OrchestratorState::FAULTED || osn.weld_state == welding::WeldState::FAULT_LATCHED)
                return IpcErrorCode::FAULT_LATCHED;
            if (ctx.cell_ctx->IsBurstSteppingActive() || ctx.cell_ctx->IsVlaStreamActive() ||
                osn.state == exec::OrchestratorState::PAUSED || osn.paused_in_seam || osn.postflow_gas_active ||
                osn.arc_enable_cmd || osn.weld_state != welding::WeldState::IDLE ||
                (ctx.cell_ctx->Positioner() != nullptr && ctx.cell_ctx->Positioner()->IsRtcpJobActive())) return IpcErrorCode::BUSY;
        }
        return IpcErrorCode::NONE;
    } catch (...) { return IpcErrorCode::BUSY; }
}
struct ResolvedIdentity { std::string client_id{}, token{}; AuthorityClientKind kind = AuthorityClientKind::UNSPECIFIED_LEGACY; };
bool ResolveRequestIdentity(const IpcEnvelope& req, ResolvedIdentity& out, std::string& out_detail) noexcept {
    try {
        const auto& p = req.payload;
        auto opt_pl = [&](const char* k, std::string& dst) -> bool {
            dst.clear();
            if (!p.is_object()) return true;
            const auto it = p.find(k);
            return (it == p.end() || it->is_null()) || (it->is_string() && (dst = it->get<std::string>(), true));
        };
        std::string pl_id, pl_kind, pl_tok;
        StrWiper pl_tok_wipe{pl_tok};
        if (!opt_pl("client_id", pl_id) || (!pl_id.empty() && !IsSafeIpcId(pl_id))) { out_detail = "invalid_client_id"; return false; }
        if (!opt_pl("client_kind", pl_kind)) { out_detail = "invalid_client_kind"; return false; }
        if (!opt_pl("mastership_token", pl_tok) || (!pl_tok.empty() && !IsPrintableAscii(pl_tok, 128u))) { out_detail = "invalid_mastership_token"; return false; }
        if (!req.client_id.empty() && !pl_id.empty() && req.client_id != pl_id) { out_detail = "conflicting_client_id"; return false; }
        if (!req.client_kind.empty() && !pl_kind.empty() && req.client_kind != pl_kind) { out_detail = "conflicting_client_kind"; return false; }
        if (!req.mastership_token.empty() && !pl_tok.empty() && req.mastership_token != pl_tok) { out_detail = "conflicting_mastership_token"; return false; }
        out.client_id = !req.client_id.empty() ? req.client_id : pl_id;
        out.token = !req.mastership_token.empty() ? req.mastership_token : pl_tok;
        if (!ParseClientKindStr(!req.client_kind.empty() ? req.client_kind : pl_kind, out.kind)) { out_detail = "unknown_client_kind"; return false; }
        if (out.kind == AuthorityClientKind::TEACHING_PROPOSAL_ONLY && !out.token.empty()) { out_detail = "teaching_mastership_token_forbidden"; return false; }
        if (out.kind == AuthorityClientKind::LOCAL_SIL_HARNESS && !out.token.empty()) { out_detail = "local_sil_mastership_token_forbidden"; return false; }
        if (StartsWithStudioPrefix(req.correlation_id)) {
            if (out.kind == AuthorityClientKind::HMI_PENDANT || out.kind == AuthorityClientKind::HMI_KUKA ||
                out.kind == AuthorityClientKind::HMI_COBOT || out.kind == AuthorityClientKind::TEACHING_PROPOSAL_ONLY ||
                out.kind == AuthorityClientKind::LOCAL_SIL_HARNESS) { out_detail = "studio_correlation_kind_mismatch"; return false; }
            if (out.kind == AuthorityClientKind::UNSPECIFIED_LEGACY) out.kind = AuthorityClientKind::STUDIO_READONLY;
        }
        return true;
    } catch (...) { out_detail = "identity_resolution_failed"; return false; }
}
const char* CurrentUserRoleStr(const ControlAuthorityContext& ctx) noexcept {
    return (ctx.cell_ctx && ctx.cell_ctx->NabotWeldMod()) ? ToString(ctx.cell_ctx->NabotWeldMod()->UserRole()) : "OPERATOR";
}
const char* CurrentOpModeStr(const ControlAuthorityContext& ctx) noexcept {
    return ctx.runner ? jobs::ToString(ctx.runner->Mode()) : "MANUAL_T1";
}
void WipeSecretKeysInObject(nlohmann::json& o) noexcept {
    for (const char* k : {"mastership_token", "admin_passcode", "passcode", "lease_token"}) {
        auto it = o.find(k);
        if (it != o.end() && it->is_string()) RoleAuthStore::WipeString(it->get_ref<std::string&>());
    }
}
}  // namespace

const char* ToString(ControlAuthorityPolicyMode mode) noexcept {
    return (mode == ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED) ? "STRICT_MASTERSHIP_REQUIRED" : "COMPAT_LEASE_ACTIVATED";
}
const char* ToString(AuthorityClientKind kind) noexcept {
    return static_cast<std::size_t>(kind) < kClientKindNames.size() ? kClientKindNames[static_cast<std::size_t>(kind)] : kClientKindNames[0];
}
bool IsTeachingProposalAllowedCommand(const std::string& type) noexcept {
    static constexpr std::array<const char*, 8u> kAllowed{"GET_TEACHING_CAPABILITIES", "GET_TEACHING_WORLD",
        "GET_TEACHING_SKILL_CATALOG", "CREATE_TEACHING_OPERATION", "VALIDATE_TEACHING_OPERATION",
        "PREVIEW_TEACHING_OPERATION", "GET_TEACHING_OPERATION_STATE", "GET_TEACHING_PREVIEW_ARTIFACT"};
    for (const char* x : kAllowed) if (type == x) return true;
    return false;
}
bool IsEmergencyStopCommand(const std::string& type, const nlohmann::json& payload) noexcept {
    if (type == "JOG_STOP" || type == "STOP_JOB" || type == "STOP_HOMING" ||
        type == "WELD_ARC_STOP" || type == "DISARM_VLA_STREAM") return true;
    if (type == "JOG_KEEPALIVE" && payload.is_object()) {
        const auto it = payload.find("deadman_held");
        return it != payload.end() && it->is_boolean() && !it->get<bool>();
    }
    return false;
}
AuthorityCommandClass ClassifyAuthorityCommand(const std::string& type, const nlohmann::json& payload) noexcept {
    if (IsEmergencyStopCommand(type, payload)) return AuthorityCommandClass::EMERGENCY_STOP;
    if (type == "ACQUIRE_CONTROL_MASTERSHIP" || type == "RENEW_CONTROL_MASTERSHIP" || type == "RELEASE_CONTROL_MASTERSHIP")
        return AuthorityCommandClass::MASTERSHIP_CONTROL;
    if (IsStudioSafeReadOnly(type)) return AuthorityCommandClass::READ_ONLY_STUDIO_SAFE;
    if (IsHmiSafeReadOnly(type)) return AuthorityCommandClass::READ_ONLY_HMI_SAFE;
    if (type == "STAGE_PREPARE") return AuthorityCommandClass::STUDIO_STAGING_PREPARE;
    if (type == "IMPORT_WELD_JOB" || type == "SET_WELD_RECIPE") return AuthorityCommandClass::STUDIO_STAGING_JOB_RECIPE;
    if (type == "SELECT_ROBOT_MODEL") return AuthorityCommandClass::STUDIO_STAGING_MODEL;
    return AuthorityCommandClass::MUTATOR;
}
void ParseOptionalClientIdentity(const nlohmann::json& j, IpcEnvelope& out) noexcept {
    out.client_id.clear(); out.client_kind.clear(); RoleAuthStore::WipeString(out.mastership_token);
    out.identity_metadata_invalid = false;
    if (IsEmergencyStopCommand(out.type, out.payload)) return;
    try {
        auto read_opt = [&](const char* k, std::string& dst, bool safe_id, std::size_t max_len) -> bool {
            const auto it = j.find(k);
            if (it == j.end() || it->is_null()) return true;
            if (!it->is_string()) return false;
            std::string v = it->get<std::string>();
            StrWiper vw{v};
            if (v.empty()) return true;
            if (safe_id ? !IsSafeIpcId(v) : !IsPrintableAscii(v, max_len)) return false;
            dst = std::move(v); return true;
        };
        if (!read_opt("client_id", out.client_id, true, 128u) || !read_opt("client_kind", out.client_kind, false, 64u) ||
            !read_opt("mastership_token", out.mastership_token, false, 128u)) {
            out.client_id.clear(); out.client_kind.clear(); RoleAuthStore::WipeString(out.mastership_token);
            out.identity_metadata_invalid = true;
        }
    } catch (...) {
        out.client_id.clear(); out.client_kind.clear(); RoleAuthStore::WipeString(out.mastership_token);
        out.identity_metadata_invalid = true;
    }
}
void WipeJsonSecrets(nlohmann::json& j) noexcept {
    if (!j.is_object()) return;
    WipeSecretKeysInObject(j);
    auto pit = j.find("payload");
    if (pit != j.end() && pit->is_object()) WipeSecretKeysInObject(*pit);
}
void WipeEnvelopeSecrets(IpcEnvelope& env) noexcept {
    RoleAuthStore::WipeString(env.mastership_token);
    if (env.payload.is_object()) WipeSecretKeysInObject(env.payload);
}

ControlAuthorityManager::ControlAuthorityManager() noexcept {
    if (IsStrictEnvEnabled()) policy_.mode = ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED;
}
ControlAuthorityManager::~ControlAuthorityManager() noexcept { RoleAuthStore::WipeString(lease_token_); }
void ControlAuthorityManager::ClearLeaseFields() noexcept {
    RoleAuthStore::WipeString(lease_token_);
    lease_active_ = false; lease_client_id_.clear();
    lease_client_kind_ = AuthorityClientKind::UNSPECIFIED_LEGACY;
    lease_ttl_ms_ = 0u; lease_acquired_ns_ = 0ULL; lease_expires_ns_ = 0ULL;
}
void ControlAuthorityManager::RevokeUnpublishedLease() noexcept {
    if (!lease_active_) return;
    ClearLeaseFields(); ++lease_epoch_; last_transition_reason_ = "audit_failed_revoked";
    pub_broadcast_prefix_ = "evt-auth-revoked-";
}
bool ControlAuthorityManager::IsStrictEnvEnabled() noexcept {
#ifdef _WIN32
    char* buf = nullptr; std::size_t len = 0u;
    if (_dupenv_s(&buf, &len, kStrictEnvVar) != 0) { std::free(buf); return true; }
    if (buf == nullptr) return false;
    const bool on = (buf[0] != '\0' && !(buf[0] == '0' && buf[1] == '\0'));
    std::free(buf); return on;
#else
    const char* val = std::getenv(kStrictEnvVar);
    return val != nullptr && val[0] != '\0' && !(val[0] == '0' && val[1] == '\0');
#endif
}
bool ControlAuthorityManager::GenerateCsprngTokenHex32(std::string& out_hex) noexcept {
    RoleAuthStore::WipeString(out_hex);
    std::array<uint8_t, 16> raw{};
    struct RawWiper {
        std::array<uint8_t, 16>& r;
        ~RawWiper() noexcept { volatile uint8_t* p = r.data(); for (std::size_t i = 0; i < r.size(); ++i) p[i] = 0u; }
    } wipe{raw};
#ifdef _WIN32
    if (!BCRYPT_SUCCESS(BCryptGenRandom(nullptr, raw.data(), static_cast<ULONG>(raw.size()), BCRYPT_USE_SYSTEM_PREFERRED_RNG))) return false;
#else
    const int fd = ::open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if (fd < 0) return false;
    std::size_t off = 0u;
    while (off < raw.size()) {
        const ssize_t n = ::read(fd, raw.data() + off, raw.size() - off);
        if (n < 0) { if (errno == EINTR) continue; ::close(fd); return false; }
        if (n == 0) { ::close(fd); return false; }
        off += static_cast<std::size_t>(n);
    }
    ::close(fd);
#endif
    try { out_hex = RoleAuthStore::HexEncode(raw.data(), raw.size()); return out_hex.size() == 32u; }
    catch (...) { RoleAuthStore::WipeString(out_hex); return false; }
}
bool ControlAuthorityManager::ConstantTimeEqualsHex32(const std::string& a, const std::string& b) noexcept {
    if (a.size() != 32u || b.size() != 32u) return false;
    volatile uint8_t diff = 0u;
    for (std::size_t i = 0; i < 32u; ++i)
        diff = static_cast<uint8_t>(diff | static_cast<uint8_t>(static_cast<unsigned char>(a[i]) ^ static_cast<unsigned char>(b[i])));
    return diff == 0u;
}
void ControlAuthorityManager::SetPolicy(ControlAuthorityPolicy policy) noexcept {
    policy_.mode = (policy.mode == ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED)
                       ? ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED : ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED;
    policy_.default_ttl_ms = (policy.default_ttl_ms >= kMinLeaseTtlMs && policy.default_ttl_ms <= kMaxLeaseTtlMs)
                                 ? policy.default_ttl_ms : kDefaultLeaseTtlMs;
}
uint64_t ControlAuthorityManager::NowNs() const noexcept {
    return (clock_fn_ != nullptr) ? clock_fn_() : dataplane::DefaultMonotonicNowNs();
}
bool ControlAuthorityManager::CheckAndExpireLease(const ControlAuthorityContext& ctx, int64_t ts_ms, bool* out_audit_ok) noexcept {
    if (out_audit_ok != nullptr) *out_audit_ok = true;
    if (!lease_active_ || NowNs() < lease_expires_ns_) return false;
    const std::string prev_client = lease_client_id_, prev_kind = ToString(lease_client_kind_);
    CutMotionAndResetRole(ctx, "mastership_lease_expired", ts_ms);
    ClearLeaseFields(); ++lease_epoch_; ++expiry_count_; last_transition_reason_ = "expired";
    pub_broadcast_prefix_ = "evt-auth-exp-";
    const bool ok = AuditAuthorityEvent(ctx, "MASTERSHIP_EXPIRED", prev_client, "EXPIRED",
                                        "kind=" + prev_kind + ";epoch=" + std::to_string(lease_epoch_) + ";motion_cut=1;role_reset=OPERATOR");
    if (out_audit_ok != nullptr) *out_audit_ok = ok;
    return true;
}

bool ControlAuthorityManager::PreCheckAndHandle(const IpcEnvelope& req, const ControlAuthorityContext& ctx, int64_t ts_ms,
                                                IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    out_err = IpcErrorCode::NONE;
    (void)CheckAndExpireLease(ctx, ts_ms);
    if (IsEmergencyStopCommand(req.type, req.payload)) return false;
    auto deny = [&](IpcErrorCode code, const std::string& detail) {
        out_err = code;
        out_resp = {kIpcSchemaV10, "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", ToString(code)}, {"detail", detail}}};
        return true;
    };
    auto reply_ok = [&](const char* type, nlohmann::json body) {
        body["ok"] = true;
        out_resp = {kIpcSchemaV10, type, req.correlation_id, ts_ms, std::move(body)};
        return true;
    };
    if (req.identity_metadata_invalid) return deny(IpcErrorCode::INVALID_ENVELOPE, "invalid_client_identity_metadata");
    ResolvedIdentity id{}; StrWiper id_wipe{id.token}; std::string id_err;
    if (!ResolveRequestIdentity(req, id, id_err)) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, id_err);
    if (id.kind == AuthorityClientKind::TEACHING_PROPOSAL_ONLY)
        return IsTeachingProposalAllowedCommand(req.type) ? false : deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "teaching_command_not_allowed");
    if (id.kind == AuthorityClientKind::LOCAL_SIL_HARNESS && !ctx.local_sil_authorized)
        return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "local_sil_harness_not_authorized");
    if (req.type == "GET_CONTROL_AUTHORITY_STATE")
        return reply_ok("CONTROL_AUTHORITY_STATE", BuildAuthorityStatePayloadJson(CurrentUserRoleStr(ctx), CurrentOpModeStr(ctx)));
    const bool is_studio = (id.kind == AuthorityClientKind::STUDIO_READONLY);
    const bool is_diag = (id.kind == AuthorityClientKind::DIAGNOSTIC_READONLY);
    const bool is_local_sil = (id.kind == AuthorityClientKind::LOCAL_SIL_HARNESS);
    auto verify_active_master = [&](const char* no_lease_detail) -> const char* {
        if (!lease_active_) return no_lease_detail;
        if (!ConstantTimeEqualsHex32(id.token, lease_token_)) return id.token.empty() ? "mastership_required" : "invalid_mastership_token";
        if (!id.client_id.empty() && id.client_id != lease_client_id_) return "mastership_client_id_mismatch";
        return nullptr;
    };

    if (req.type == "ACQUIRE_CONTROL_MASTERSHIP") {
        if (is_studio || is_diag || is_local_sil) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "studio_cannot_acquire_mastership");
        if (id.client_id.empty()) return deny(IpcErrorCode::INVALID_PAYLOAD, "missing_client_id");
        uint32_t ttl_ms = policy_.default_ttl_ms;
        if (!ParseOptionalTtlMs(req.payload, policy_.default_ttl_ms, ttl_ms)) return deny(IpcErrorCode::INVALID_PAYLOAD, "invalid_lease_ttl_ms");
        bool force = false;
        if (const auto fit = req.payload.find("force"); fit != req.payload.end()) {
            if (!fit->is_boolean()) return deny(IpcErrorCode::INVALID_PAYLOAD, "invalid_force_flag");
            force = fit->get<bool>();
        }
        std::string admin_pw; StrWiper pw_wipe{admin_pw};
        if (force) {
            const auto pit = req.payload.find("admin_passcode");
            if (pit == req.payload.end() || !pit->is_string() || pit->get_ref<const std::string&>().empty() ||
                pit->get_ref<const std::string&>().size() > RoleAuthStore::kMaxPasscodeBytes)
                return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "admin_passcode_required_for_force_takeover");
            admin_pw = pit->get<std::string>();
            RoleAuthStore fb_store{};
            const RoleAuthStore& store = (ctx.cell_ctx && ctx.cell_ctx->NabotWeldMod()) ? ctx.cell_ctx->NabotWeldMod()->AuthStore() : fb_store;
            const std::filesystem::path troot = ctx.cell_ctx ? ctx.cell_ctx->ToolsRoot() : ctx.fallback_tools_root;
            RoleAuthSource src = RoleAuthSource::NONE;
            const RoleAuthStatus ast = store.VerifyRolePasscode(troot, AuthRole::ADMIN, admin_pw, src);
            if (ast == RoleAuthStatus::CONFIG_REQUIRED_MISSING) return deny(IpcErrorCode::PREFLIGHT_FAILED, "auth_config_required");
            if (ast == RoleAuthStatus::CONFIG_CORRUPT) return deny(IpcErrorCode::PREFLIGHT_FAILED, "auth_config_corrupt");
            if (ast != RoleAuthStatus::OK) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "invalid_admin_passcode");
        } else if (lease_active_) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "mastership_already_held");

        std::string new_tok; StrWiper nt_wipe{new_tok};
        if (!GenerateCsprngTokenHex32(new_tok)) return deny(IpcErrorCode::IO_ERROR, "csprng_failed");
        const bool was_active = lease_active_;
        const std::string prev_client = was_active ? lease_client_id_ : std::string{};
        CutMotionAndResetRole(ctx, was_active ? "mastership_force_takeover" : "mastership_acquired", ts_ms);
        if (was_active) RoleAuthStore::WipeString(lease_token_);
        const AuthorityClientKind eff_kind = (id.kind == AuthorityClientKind::UNSPECIFIED_LEGACY) ? AuthorityClientKind::HMI_PENDANT : id.kind;
        const uint64_t now_ns = NowNs();
        lease_active_ = true; lease_token_ = new_tok; lease_client_id_ = id.client_id; lease_client_kind_ = eff_kind;
        lease_ttl_ms_ = ttl_ms; lease_acquired_ns_ = now_ns; lease_expires_ns_ = SaturatingAddNs(now_ns, ttl_ms);
        ++lease_epoch_; last_transition_reason_ = was_active ? "force_takeover" : "acquired";
        pub_broadcast_prefix_ = was_active ? "evt-auth-takeover-" : "evt-auth-acq-";
        const std::string det = "kind=" + std::string(ToString(eff_kind)) + ";epoch=" + std::to_string(lease_epoch_) +
                                ";ttl_ms=" + std::to_string(ttl_ms) + (was_active ? (";prev=" + prev_client) : "");
        if (!AuditAuthorityEvent(ctx, was_active ? "MASTERSHIP_FORCE_TAKEOVER" : "MASTERSHIP_ACQUIRED", id.client_id, "ACCEPT", det)) {
            ClearLeaseFields(); last_transition_reason_ = "audit_failed_revoked";
            return deny(IpcErrorCode::LOG_ERROR, "control_authority_log_failed");
        }
        if (was_active) ++takeover_count_;
        return reply_ok("CONTROL_MASTERSHIP_ACQUIRED", {
            {"lease_token", new_tok}, {"lease_epoch", lease_epoch_}, {"client_id", lease_client_id_}, {"client_kind", ToString(lease_client_kind_)},
            {"lease_ttl_ms", lease_ttl_ms_}, {"remaining_ttl_ms", static_cast<uint64_t>(lease_ttl_ms_)}, {"force_takeover", was_active}, {"previous_client_id", prev_client}
        });
    }
    if (req.type == "RENEW_CONTROL_MASTERSHIP") {
        if (is_studio || is_diag || is_local_sil) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "studio_cannot_renew_mastership");
        if (const char* err = verify_active_master("no_active_mastership_lease"); err != nullptr) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, err);
        uint32_t ttl_ms = lease_ttl_ms_;
        if (!ParseOptionalTtlMs(req.payload, lease_ttl_ms_, ttl_ms)) return deny(IpcErrorCode::INVALID_PAYLOAD, "invalid_lease_ttl_ms");
        lease_ttl_ms_ = ttl_ms; lease_expires_ns_ = SaturatingAddNs(NowNs(), ttl_ms); last_transition_reason_ = "renewed";
        return reply_ok("CONTROL_MASTERSHIP_RENEWED", {
            {"lease_epoch", lease_epoch_}, {"client_id", lease_client_id_}, {"client_kind", ToString(lease_client_kind_)},
            {"lease_ttl_ms", lease_ttl_ms_}, {"remaining_ttl_ms", static_cast<uint64_t>(lease_ttl_ms_)}
        });
    }
    if (req.type == "RELEASE_CONTROL_MASTERSHIP") {
        if (is_studio || is_diag || is_local_sil) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "studio_cannot_release_mastership");
        if (const char* err = verify_active_master("no_active_mastership_lease"); err != nullptr) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, err);
        const std::string prev_client = lease_client_id_, prev_kind = ToString(lease_client_kind_);
        CutMotionAndResetRole(ctx, "mastership_released", ts_ms);
        ClearLeaseFields(); ++lease_epoch_; last_transition_reason_ = "released"; pub_broadcast_prefix_ = "evt-auth-rel-";
        if (!AuditAuthorityEvent(ctx, "MASTERSHIP_RELEASED", prev_client, "ACCEPT",
                                 "kind=" + prev_kind + ";epoch=" + std::to_string(lease_epoch_) + ";motion_cut=1;role_reset=OPERATOR"))
            return deny(IpcErrorCode::LOG_ERROR, "control_authority_log_failed");
        return reply_ok("CONTROL_MASTERSHIP_RELEASED", {
            {"released", true}, {"lease_epoch", lease_epoch_}, {"previous_client_id", prev_client}, {"motion_cut", true}, {"role_reset_to", "OPERATOR"}
        });
    }

    const AuthorityCommandClass cls = ClassifyAuthorityCommand(req.type, req.payload);
    const bool strict = (policy_.mode == ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED);
    if (is_diag) return (cls == AuthorityCommandClass::READ_ONLY_STUDIO_SAFE) ? false : deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "diagnostic_readonly_denied");
    if (is_local_sil) {
        if (cls == AuthorityCommandClass::READ_ONLY_STUDIO_SAFE ||
            req.type == "GET_WAVE8_CELL_OPS_STATE" || req.type == "GET_WELD_STATE" || req.type == "GET_IO_STATE") return false;
        if (cls == AuthorityCommandClass::STUDIO_STAGING_PREPARE) {
            const auto st = CheckCellIdleForStudioStaging(ctx);
            return (st == IpcErrorCode::NONE) ? false : deny(st, "studio_staging_requires_cell_idle");
        }
        if (req.type == "IMPORT_WELD_JOB" || req.type == "SET_WELD_RECIPE" || req.type == "WEAVE_CONFIG" ||
            req.type == "SELECT_ROBOT_MODEL" || req.type == "START_HOMING" || req.type == "SET_OPERATION_MODE" ||
            req.type == "ACKNOWLEDGE_SAFETY_FAULT") {
            return lease_active_ ? deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "CONTROL_AUTHORITY_MASTERSHIP_HELD") : false;
        }
        if (req.type == "START_JOB") {
            if (lease_active_) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "CONTROL_AUTHORITY_MASTERSHIP_HELD");
            const bool t1_ok = req.payload.is_object() && req.payload.contains("allow_t1_dry_run") &&
                               req.payload["allow_t1_dry_run"].is_boolean() && req.payload["allow_t1_dry_run"].get<bool>();
            const bool bad_dr = req.payload.is_object() && req.payload.contains("dry_run") &&
                                (!req.payload["dry_run"].is_boolean() || !req.payload["dry_run"].get<bool>());
            return (t1_ok && !bad_dr) ? false : deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "local_sil_requires_dry_run");
        }
        return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "local_sil_command_not_allowed");
    }
    if (is_studio) {
        if (cls == AuthorityCommandClass::READ_ONLY_STUDIO_SAFE) return false;
        if (cls == AuthorityCommandClass::STUDIO_STAGING_PREPARE) {
            const auto st = CheckCellIdleForStudioStaging(ctx);
            return (st == IpcErrorCode::NONE) ? false : deny(st, "studio_staging_requires_cell_idle");
        }
        if (cls == AuthorityCommandClass::STUDIO_STAGING_JOB_RECIPE) {
            const auto st = CheckCellIdleForStudioStaging(ctx);
            if (st != IpcErrorCode::NONE) return deny(st, "studio_staging_requires_cell_idle");
            return lease_active_ ? deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "CONTROL_AUTHORITY_MASTERSHIP_HELD") : false;
        }
        if (cls == AuthorityCommandClass::STUDIO_STAGING_MODEL) {
            if (lease_active_ || strict) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "studio_select_model_blocked_under_mastership");
            const auto st = CheckCellIdleForStudioStaging(ctx);
            return (st == IpcErrorCode::NONE) ? false : deny(st, "studio_staging_requires_cell_idle");
        }
        return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "studio_command_not_allowed");
    }
    if (cls == AuthorityCommandClass::READ_ONLY_STUDIO_SAFE || cls == AuthorityCommandClass::READ_ONLY_HMI_SAFE) return false;
    if (!lease_active_ && !strict) return false;
    if (const char* err = verify_active_master("mastership_required"); err != nullptr) return deny(IpcErrorCode::CONTROL_AUTHORITY_DENIED, err);
    return false;
}

ControlAuthoritySnapshot ControlAuthorityManager::Snapshot() const {
    ControlAuthoritySnapshot s{};
    s.policy_mode = policy_.mode; s.mastership_strict_mode = (policy_.mode == ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED);
    s.studio_allowlist_server_enforced = true; s.hardware_safety_owned = true;
    const uint64_t now_ns = NowNs();
    const bool live = lease_active_ && (now_ns < lease_expires_ns_);
    s.mastership_active = live; s.exclusive_mastership_enforced = s.mastership_strict_mode || live;
    s.role_model = s.exclusive_mastership_enforced ? "LEASE_SCOPED_ROLE" : "DAEMON_GLOBAL_ROLE";
    if (live) { s.client_id = lease_client_id_; s.client_kind = ToString(lease_client_kind_); s.lease_ttl_ms = lease_ttl_ms_; s.remaining_ttl_ms = (lease_expires_ns_ - now_ns) / kNsPerMs; }
    s.mastership_epoch = lease_epoch_; s.expiry_count = expiry_count_; s.takeover_count = takeover_count_; s.last_transition_reason = last_transition_reason_;
    return s;
}
nlohmann::json ControlAuthorityManager::BuildCapabilitiesControlAuthorityJson(const char* user_role, const char* op_mode) const {
    const auto s = Snapshot();
    return {
        {"role_model", s.role_model}, {"current_user_role", (user_role && user_role[0]) ? user_role : "OPERATOR"},
        {"exclusive_mastership_enforced", s.exclusive_mastership_enforced}, {"studio_allowlist_server_enforced", s.studio_allowlist_server_enforced},
        {"hardware_safety_owned", s.hardware_safety_owned}, {"operation_mode", (op_mode && op_mode[0]) ? op_mode : "MANUAL_T1"},
        {"mastership_lease_supported", true}, {"mastership_strict_mode", s.mastership_strict_mode}, {"mastership_active", s.mastership_active},
        {"mastership_client_id", s.client_id}, {"mastership_client_kind", s.client_kind},
        {"mastership_lease_ttl_ms", s.lease_ttl_ms}, {"mastership_epoch", s.mastership_epoch}
    };
}
nlohmann::json ControlAuthorityManager::BuildAuthorityStatePayloadJson(const char* user_role, const char* op_mode) const {
    const auto s = Snapshot();
    auto j = BuildCapabilitiesControlAuthorityJson(user_role, op_mode);
    j["policy_mode"] = ToString(s.policy_mode); j["mastership_remaining_ttl_ms"] = s.remaining_ttl_ms;
    j["expiry_count"] = s.expiry_count; j["takeover_count"] = s.takeover_count; j["last_transition_reason"] = s.last_transition_reason;
    return j;
}
}  // namespace robotcontroller::ipc
