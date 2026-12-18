// Non-RT fail-closed daemon boot policy, atomic ready-file helper, isolation check, audit detector & bounded teaching ingress pump (AI-TEACH-01-SH04, R3).
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include <nlohmann/json.hpp>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif
namespace robotcontroller::ipc {
namespace {
constexpr bool kTeachingServicesReadyInSh04 = false; constexpr std::size_t kTeachingPollBurstCap = 8u;
bool IsStrictSimOnlyBackend(const BackendDescriptor& raw) noexcept { return raw.backend_kind == ControllerBackendKind::SIMULATED && raw.execution_model == ExecutionModelKind::CYCLIC_SETPOINT && !raw.hardware_validated; }
bool ValidateTeachingEndpointConfig(const TeachingEndpointConfig& ep, std::wstring& out_pipe_name) noexcept { out_pipe_name.clear(); return ep.frame_timeout_ms >= TeachingRestrictedEndpoint::kMinFrameTimeoutMs && ep.frame_timeout_ms <= TeachingRestrictedEndpoint::kMaxFrameTimeoutMs && ep.idle_timeout_ms >= ep.frame_timeout_ms && ep.idle_timeout_ms <= TeachingRestrictedEndpoint::kMaxIdleTimeoutMs && TeachingRestrictedEndpoint::BuildPipeName(ep.instance_suffix, out_pipe_name); }
RoleAuthStatus ProbeStrictConfiguredAuth(const RoleAuthStore* live_store, const std::filesystem::path& tools_root, RoleAuthSource& out_src) noexcept try {
    out_src = RoleAuthSource::NONE; if (live_store != nullptr) return live_store->RequireConfiguredAuth() ? live_store->VerifyRolePasscode(tools_root, AuthRole::EXPERT, "", out_src) : RoleAuthStatus::CONFIG_CORRUPT;
    RoleAuthStore strict_store{}; strict_store.SetRequireConfiguredAuth(true); return strict_store.VerifyRolePasscode(tools_root, AuthRole::EXPERT, "", out_src);
} catch (...) { out_src = RoleAuthSource::NONE; return RoleAuthStatus::CONFIG_CORRUPT; }
enum class RespAuditKind : uint8_t { NORMAL = 0, EXPLICIT_LOG_ERROR = 1, INVALID = 2 };
RespAuditKind ClassifyResponseAudit(std::string_view resp_json) noexcept try {
    if (resp_json.empty()) return RespAuditKind::INVALID;
    const auto j = nlohmann::json::parse(resp_json.begin(), resp_json.end(), nullptr, false); if (j.is_discarded() || !j.is_object()) return RespAuditKind::INVALID;
    const auto it_t = j.find("type"), it_p = j.find("payload"); if (it_t == j.end() || !it_t->is_string() || it_p == j.end() || !it_p->is_object()) return RespAuditKind::INVALID;
    const auto it_ec = it_p->find("error_code"); const bool is_log_ec = (it_ec != it_p->end() && it_ec->is_string() && it_ec->get_ref<const std::string&>() == "LOG_ERROR");
    if (it_t->get_ref<const std::string&>() != "ERROR") { return is_log_ec ? RespAuditKind::INVALID : RespAuditKind::NORMAL; } if (!is_log_ec) return RespAuditKind::NORMAL;
    const auto it_sv = j.find("schema_version"), it_cid = j.find("correlation_id"), it_ts = j.find("ts_ms"), it_ok = it_p->find("ok");
    const bool sv_ok = (it_sv != j.end() && it_sv->is_string() && (it_sv->get_ref<const std::string&>() == kIpcSchemaV10 || it_sv->get_ref<const std::string&>() == kIpcSchemaV11 || it_sv->get_ref<const std::string&>() == kIpcSchemaV12));
    return (sv_ok && it_cid != j.end() && it_cid->is_string() && it_ts != j.end() && it_ts->is_number_integer() && it_ok != it_p->end() && it_ok->is_boolean() && !it_ok->get<bool>()) ? RespAuditKind::EXPLICIT_LOG_ERROR : RespAuditKind::INVALID;
} catch (...) { return RespAuditKind::INVALID; }
bool AuditCountsFailed(bool logger_open, uint64_t exp_b, uint64_t exp_a, std::size_t ui_b, std::size_t ui_a) noexcept { return !logger_open || exp_a < exp_b || ui_a < ui_b || (ui_a - ui_b) < 1u || static_cast<uint64_t>((ui_a - ui_b) - 1u) < (exp_a - exp_b); }
bool AnyStopRequested(const std::atomic<bool>& stop_req, const std::atomic<bool>* ext_stop) noexcept { return stop_req.load(std::memory_order_acquire) || (ext_stop && ext_stop->load(std::memory_order_acquire)); }
}  // namespace
const char* ToString(TeachingBootRejectReason reason) noexcept {
    static constexpr const char* kNames[] = {"NONE", "NON_SIM_BACKEND", "AUTH_CONFIG_MISSING", "AUTH_CONFIG_CORRUPT", "INVALID_TEACHING_SID", "INVALID_TEACHING_ENDPOINT_CONFIG", "ISOLATION_PROBE_MISSING", "ISOLATION_CHECK_FAILED", "RESTRICTED_BIND_FAILED"};
    const auto idx = static_cast<std::size_t>(reason); return idx < (sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "UNKNOWN";
}
namespace detail {
bool StageExclusiveTempFile(const std::filesystem::path& tmp, std::string_view body) noexcept try {
#ifdef _WIN32
    HANDLE h = ::CreateFileW(tmp.c_str(), GENERIC_WRITE, 0u, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr); if (h == INVALID_HANDLE_VALUE) return false;
    DWORD wr = 0u; const bool ok = (::WriteFile(h, body.data(), static_cast<DWORD>(body.size()), &wr, nullptr) != FALSE) && (wr == body.size()); ::CloseHandle(h);
    if (!ok) { (void)::DeleteFileW(tmp.c_str()); } return ok;
#else
    const int fd = ::open(tmp.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0600); if (fd < 0) return false;
    const bool ok = (::write(fd, body.data(), body.size()) == static_cast<ssize_t>(body.size())); ::close(fd);
    if (!ok) { (void)::unlink(tmp.c_str()); } return ok;
#endif
} catch (...) { return false; }
bool PublishStagedTempNoReplace(const std::filesystem::path& tmp, const std::filesystem::path& dst) noexcept try {
#ifdef _WIN32
    if (::MoveFileExW(tmp.c_str(), dst.c_str(), 0u) != FALSE) { return true; } (void)::DeleteFileW(tmp.c_str()); return false;
#else
    const bool moved = (::link(tmp.c_str(), dst.c_str()) == 0); (void)::unlink(tmp.c_str()); return moved;
#endif
} catch (...) { return false; }
bool EvaluateTeachingBootPolicyDecision(bool requested, bool strict_env_or_flag, BackendDescriptor raw_backend, RoleAuthStatus auth_status, RoleAuthSource auth_source, bool endpoint_cfg_valid, bool sid_syntax_ok, bool has_isolation_probe, bool sid_os_valid, bool check_runtime_stage, bool isolation_passed, bool restricted_bind_ok, bool services_ready_input, TeachingBootSnapshot& out_snap) noexcept {
    (void)services_ready_input; auto rej = [&](TeachingBootRejectReason r) noexcept { out_snap.reject_reason = r; return false; };
    out_snap = {}; out_snap.requested = requested; out_snap.services_ready = kTeachingServicesReadyInSh04; out_snap.capability_enabled = false;
    if (!requested) { out_snap.strict_mastership_enforced = strict_env_or_flag; return true; } out_snap.strict_mastership_enforced = true;
    if (!IsStrictSimOnlyBackend(raw_backend)) { return rej(TeachingBootRejectReason::NON_SIM_BACKEND); } out_snap.sim_backend_verified = true;
    if (auth_status == RoleAuthStatus::CONFIG_REQUIRED_MISSING) { return rej(TeachingBootRejectReason::AUTH_CONFIG_MISSING); }
    if (auth_status != RoleAuthStatus::INVALID_CREDENTIALS || auth_source != RoleAuthSource::NONE) { return rej(TeachingBootRejectReason::AUTH_CONFIG_CORRUPT); } out_snap.configured_auth_verified = true;
    if (!endpoint_cfg_valid) { return rej(TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG); } if (!sid_syntax_ok) { return rej(TeachingBootRejectReason::INVALID_TEACHING_SID); }
    if (!has_isolation_probe) { return rej(TeachingBootRejectReason::ISOLATION_PROBE_MISSING); } if (!sid_os_valid) { return rej(TeachingBootRejectReason::INVALID_TEACHING_SID); }
    if (!check_runtime_stage) { return true; } if (!isolation_passed) { return rej(TeachingBootRejectReason::ISOLATION_CHECK_FAILED); } out_snap.transport_isolated = true;
    if (!restricted_bind_ok) { return rej(TeachingBootRejectReason::RESTRICTED_BIND_FAILED); } out_snap.restricted_endpoint_bound = true; return true;
}
bool EvaluateTeachingBootPrecheck(const ControllerDaemonConfig& cfg, bool strict_env_or_flag, TeachingBootSnapshot& out_snap, std::wstring& out_pipe_name) noexcept try {
    out_pipe_name.clear();
    if (!cfg.enable_ai_teaching_sim || !IsStrictSimOnlyBackend(cfg.backend_desc)) return EvaluateTeachingBootPolicyDecision(cfg.enable_ai_teaching_sim, strict_env_or_flag, cfg.backend_desc, RoleAuthStatus::CONFIG_REQUIRED_MISSING, RoleAuthSource::NONE, false, false, false, false, false, false, false, false, out_snap);
    RoleAuthSource auth_src = RoleAuthSource::NONE; const RoleAuthStatus auth_st = ProbeStrictConfiguredAuth(nullptr, cfg.tools_dir.empty() ? (cfg.jobs_dir / "tools") : cfg.tools_dir, auth_src);
    const bool auth_ok = (auth_st == RoleAuthStatus::INVALID_CREDENTIALS && auth_src == RoleAuthSource::NONE);
    const bool ep_ok = auth_ok && !cfg.data_root.empty() && ValidateTeachingEndpointConfig(cfg.teaching_endpoint, out_pipe_name);
    const bool sid_syn = ep_ok && TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(cfg.teaching_endpoint.teaching_user_sid), has_probe = sid_syn && static_cast<bool>(cfg.teaching_isolation_probe_fn), sid_os = has_probe && TeachingRestrictedEndpoint::ValidateTeachingSid(cfg.teaching_endpoint.teaching_user_sid);
    const bool ok = EvaluateTeachingBootPolicyDecision(true, strict_env_or_flag, cfg.backend_desc, auth_st, auth_src, ep_ok, sid_syn, has_probe, sid_os, false, false, false, false, out_snap);
    if (!ok) { out_pipe_name.clear(); } return ok;
} catch (...) { out_pipe_name.clear(); out_snap = {}; out_snap.requested = cfg.enable_ai_teaching_sim; out_snap.strict_mastership_enforced = cfg.enable_ai_teaching_sim || strict_env_or_flag; out_snap.reject_reason = TeachingBootRejectReason::AUTH_CONFIG_CORRUPT; return false; }
bool VerifyGenericEndpointIsolation(const TeachingIsolationProbeFn& probe, std::string_view bound_rep, std::string_view bound_pub, std::wstring_view teaching_sid) noexcept try {
    return probe && !bound_rep.empty() && !bound_pub.empty() && TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(teaching_sid) && probe(bound_rep, bound_pub, teaching_sid);
} catch (...) { return false; }
bool HasTeachingAuditFailure(std::string_view resp_json, bool logger_open, uint64_t exp_before, uint64_t exp_after, std::size_t ui_before, std::size_t ui_after) noexcept { return ClassifyResponseAudit(resp_json) != RespAuditKind::NORMAL || AuditCountsFailed(logger_open, exp_before, exp_after, ui_before, ui_after); }
bool RunAuditedTeachingCallback(ControlAuthorityManager* authority, dataplane::SessionEventLogger* logger, uint64_t d3_before, bool (*sync_d1_fn)(void*, uint64_t) noexcept, void* sync_d1_ctx, bool& draining, bool& ep_faulted, bool& log_faulted, std::atomic<bool>& stop_req, std::string (*dispatch_fn)(void*, std::string_view), void* dispatch_ctx, std::string_view raw, std::string& resp) noexcept {
    bool entered = false;
    try {
        if (!authority || !dispatch_fn || draining || ep_faulted || stop_req.load(std::memory_order_acquire)) return false;
        if (!logger || !logger->IsOpen()) { log_faulted = true; stop_req.store(true, std::memory_order_release); return false; }
        (void)logger->DrainRecentEventTs(nullptr, 0u); const uint64_t exp_b = authority->Snapshot().expiry_count; const std::size_t ui_b = logger->CurrentSummary().ui_events;
        entered = true; resp = dispatch_fn(dispatch_ctx, raw);
        const uint64_t exp_a = authority->Snapshot().expiry_count; const bool open_a = logger->IsOpen(); const std::size_t ui_a = open_a ? logger->CurrentSummary().ui_events : ui_b;
        const RespAuditKind rkind = ClassifyResponseAudit(resp); const bool d1_ok = (sync_d1_fn == nullptr) || sync_d1_fn(sync_d1_ctx, d3_before);
        if (!d1_ok || rkind != RespAuditKind::NORMAL || AuditCountsFailed(open_a, exp_b, exp_a, ui_b, ui_a)) { log_faulted = true; stop_req.store(true, std::memory_order_release); if (rkind != RespAuditKind::EXPLICIT_LOG_ERROR) { RoleAuthStore::WipeString(resp); return false; } }
        return !resp.empty();
    } catch (...) { RoleAuthStore::WipeString(resp); if (entered) { if (sync_d1_fn != nullptr) { (void)sync_d1_fn(sync_d1_ctx, d3_before); } log_faulted = true; stop_req.store(true, std::memory_order_release); } return false; }
}
bool DispatchTeachingRequestAudited(IpcDispatcher* dispatcher, dataplane::SessionEventLogger* logger, uint64_t d3_before, bool (*sync_d1_fn)(void*, uint64_t) noexcept, void* sync_d1_ctx, bool& draining, bool& ep_faulted, bool& log_faulted, std::atomic<bool>& stop_req, const TeachingPeerIdentity& peer, std::string_view raw, std::string& resp) noexcept {
    if (!dispatcher) return false;
    struct Ctx { IpcDispatcher* d; const TeachingPeerIdentity* p; } ctx{dispatcher, &peer};
    return RunAuditedTeachingCallback(&dispatcher->ControlAuthority(), logger, d3_before, sync_d1_fn, sync_d1_ctx, draining, ep_faulted, log_faulted, stop_req, +[](void* c, std::string_view r) { auto* x = static_cast<Ctx*>(c); return x->d->HandleTeachingRequest(*x->p, r); }, &ctx, raw, resp);
}
void StepTeachingPollDecision(TeachingPollResult r, bool& io_draining, bool& out_had_activity, bool& out_stopped, bool& out_faulted, bool& out_continue, bool& out_req_stop) noexcept {
    out_continue = out_req_stop = false;
    if (r == TeachingPollResult::IDLE) { return; } if (r == TeachingPollResult::REJECTED) { out_had_activity = true; return; }
    if (r == TeachingPollResult::PROGRESS || r == TeachingPollResult::REPLIED) { out_had_activity |= (r == TeachingPollResult::REPLIED); out_continue = true; return; }
    if (r == TeachingPollResult::STOPPING || r == TeachingPollResult::STOPPED) { io_draining = (r == TeachingPollResult::STOPPING); out_stopped |= (r == TeachingPollResult::STOPPED); return; }
    io_draining = true; out_faulted = true; out_req_stop = true;
}
void PumpTeachingDefaultBurst(TeachingPollResult (*poll_fn)(void*) noexcept, void* ctx, void (*req_stop_fn)(void*) noexcept, bool& io_draining, bool& out_had_activity, bool& out_stopped, bool& out_faulted) noexcept {
    out_had_activity = out_stopped = out_faulted = false;
    for (std::size_t i = 0u; poll_fn && i < kTeachingPollBurstCap; ++i) {
        bool cont = false, req_stop = false; StepTeachingPollDecision(poll_fn(ctx), io_draining, out_had_activity, out_stopped, out_faulted, cont, req_stop);
        if (req_stop && req_stop_fn) { req_stop_fn(ctx); } if (!cont) break;
    }
}
void PollTeachingEndpointOnOwner(std::unique_ptr<TeachingRestrictedEndpoint>& ep, bool& faulted, bool& draining, std::mutex& state_mtx, std::wstring& bound_pipe, TeachingBootSnapshot& snap) noexcept {
    if (!ep || faulted) return;
    bool act = false, stopped = false, f = false; PumpTeachingDefaultBurst(+[](void* c) noexcept { return static_cast<TeachingRestrictedEndpoint*>(c)->PollOnce(); }, ep.get(), +[](void* c) noexcept { static_cast<TeachingRestrictedEndpoint*>(c)->RequestStop(); }, draining, act, stopped, f);
    if (!f && !stopped) { return; } if (f) { faulted = true; } else { ep.reset(); }
    try { std::lock_guard<std::mutex> lk(state_mtx); bound_pipe.clear(); snap.restricted_endpoint_bound = false; if (f) snap.reject_reason = TeachingBootRejectReason::RESTRICTED_BIND_FAILED; } catch (...) {}
}
bool CloseTeachingEndpointOnOwner(std::unique_ptr<TeachingRestrictedEndpoint>& ep, bool& faulted, bool& draining, std::mutex& state_mtx, std::wstring& bound_pipe, TeachingBootSnapshot& snap) noexcept {
    bool ep_stopped = true; if (ep) { ep_stopped = ep->Stop(); ep.reset(); } faulted = false; draining = false;
    try { std::lock_guard<std::mutex> lk(state_mtx); bound_pipe.clear(); snap.restricted_endpoint_bound = false; snap.capability_enabled = false; if (!ep_stopped && snap.reject_reason == TeachingBootRejectReason::NONE) snap.reject_reason = TeachingBootRejectReason::RESTRICTED_BIND_FAILED; } catch (...) {} return ep_stopped;
}
DaemonStatus ActivateTeachingEndpointOnOwner(const ControllerDaemonConfig& cfg, const RoleAuthStore& live_store, const std::filesystem::path& tools_root, std::string_view rep_ep, std::string_view pub_ep, const std::atomic<bool>& stop_req, TeachingRestrictedEndpoint::Handler handler, std::unique_ptr<TeachingRestrictedEndpoint>& ep, TeachingBootSnapshot& boot_snap, bool& early_stop) noexcept try {
    auto eval_rt = [&](RoleAuthStatus st, RoleAuthSource src, bool iso, bool bind) noexcept { (void)EvaluateTeachingBootPolicyDecision(true, true, cfg.backend_desc, st, src, true, true, true, true, true, iso, bind, false, boot_snap); };
    if (AnyStopRequested(stop_req, cfg.external_stop_flag)) { early_stop = true; return DaemonStatus::OK; }
    const bool iso_ok = VerifyGenericEndpointIsolation(cfg.teaching_isolation_probe_fn, rep_ep, pub_ep, cfg.teaching_endpoint.teaching_user_sid);
    if (AnyStopRequested(stop_req, cfg.external_stop_flag)) { early_stop = true; return DaemonStatus::OK; } if (!iso_ok) { eval_rt(RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::NONE, false, false); return DaemonStatus::INVALID_CONFIG; }
    RoleAuthSource auth_src = RoleAuthSource::NONE; const RoleAuthStatus auth_st = ProbeStrictConfiguredAuth(&live_store, tools_root, auth_src);
    if (auth_st != RoleAuthStatus::INVALID_CREDENTIALS || auth_src != RoleAuthSource::NONE) { eval_rt(auth_st, auth_src, false, false); return DaemonStatus::INVALID_CONFIG; }
    if (AnyStopRequested(stop_req, cfg.external_stop_flag)) { early_stop = true; return DaemonStatus::OK; }
    ep = std::make_unique<TeachingRestrictedEndpoint>(); const bool bind_ok = ep->Start(cfg.teaching_endpoint, std::move(handler)); eval_rt(auth_st, auth_src, true, bind_ok);
    if (!bind_ok) { ep.reset(); return DaemonStatus::BIND_FAILED; } if (AnyStopRequested(stop_req, cfg.external_stop_flag)) { early_stop = true; } return DaemonStatus::OK;
} catch (...) { if (ep) { (void)ep->Stop(); ep.reset(); } (void)EvaluateTeachingBootPolicyDecision(true, true, cfg.backend_desc, RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::NONE, true, true, true, true, true, true, false, false, boot_snap); return DaemonStatus::WORKER_FAILED; }
}  // namespace detail
}  // namespace robotcontroller::ipc
