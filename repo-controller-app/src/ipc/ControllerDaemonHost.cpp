#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/exec/TeachingSafetyInterlock.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp"
#include "robotcontroller/ipc/VlaStreamIpcModule.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

namespace robotcontroller::ipc {
namespace detail {
bool StageExclusiveTempFile(const std::filesystem::path& tmp, std::string_view body) noexcept; bool PublishStagedTempNoReplace(const std::filesystem::path& tmp, const std::filesystem::path& dst) noexcept;
bool EvaluateTeachingBootPrecheck(const ControllerDaemonConfig& cfg, bool strict_env_or_flag, TeachingBootSnapshot& out_snap, std::wstring& out_pipe_name) noexcept;
bool DispatchTeachingRequestAudited(IpcDispatcher* dispatcher, dataplane::SessionEventLogger* logger, uint64_t d3_before, bool (*sync_d1_fn)(void*, uint64_t) noexcept, void* sync_d1_ctx, bool& draining, bool& ep_faulted, bool& log_faulted, std::atomic<bool>& stop_req, const TeachingPeerIdentity& peer, std::string_view raw, std::string& resp) noexcept;
void PumpTeachingDefaultBurst(TeachingPollResult (*poll_fn)(void*) noexcept, void* ctx, void (*req_stop_fn)(void*) noexcept, bool& io_draining, bool& out_had_activity, bool& out_stopped, bool& out_faulted) noexcept;
void PollTeachingEndpointOnOwner(std::unique_ptr<TeachingRestrictedEndpoint>& ep, bool& faulted, bool& draining, std::mutex& state_mtx, std::wstring& bound_pipe, TeachingBootSnapshot& snap) noexcept; bool CloseTeachingEndpointOnOwner(std::unique_ptr<TeachingRestrictedEndpoint>& ep, bool& faulted, bool& draining, std::mutex& state_mtx, std::wstring& bound_pipe, TeachingBootSnapshot& snap) noexcept;
DaemonStatus ActivateTeachingEndpointOnOwner(const ControllerDaemonConfig& cfg, const RoleAuthStore& live_store, const std::filesystem::path& tools_root, std::string_view rep_ep, std::string_view pub_ep, const std::atomic<bool>& stop_req, TeachingRestrictedEndpoint::Handler handler, std::unique_ptr<TeachingRestrictedEndpoint>& ep, TeachingBootSnapshot& boot_snap, bool& early_stop) noexcept;
}  // namespace detail
namespace {
static_assert(std::atomic<bool>::is_always_lock_free, "RequestStop latch must be lock-free for signal safety");
std::string ResolvePerceptionEndpoint(const std::string& configured) {
    if (!configured.empty()) return configured;
    std::string s;
#ifdef _WIN32
    char* val = nullptr; std::size_t len = 0;
    if (_dupenv_s(&val, &len, "ROBOTCONTROLLER_PERCEPTION_REP") == 0 && val != nullptr) { s.assign(val); std::free(val); }
#else
    if (const char* v = std::getenv("ROBOTCONTROLLER_PERCEPTION_REP"); v != nullptr) s.assign(v);
#endif
    if (s.size() > 256u || !(s.compare(0, 6, "tcp://") == 0 || s.compare(0, 9, "inproc://") == 0)) return {};
    for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu) return {};
    return s;
}
uint64_t CurrentProcessId() noexcept {
#ifdef _WIN32
    return static_cast<uint64_t>(_getpid());
#else
    return static_cast<uint64_t>(getpid());
#endif
}
bool ValidateDaemonConfig(const ControllerDaemonConfig& c) {
    std::error_code ec;
    if (c.rep_endpoint.empty() || c.pub_endpoint.empty() || c.packages_dir.empty() || c.jobs_dir.empty() ||
        c.jog_watchdog_ns == 0ULL || c.cycle_sleep_us < 50u || c.cycle_sleep_us > 50000u ||
        c.d1_decimation_stride == 0u || c.d1_decimation_stride > 1000u || c.pub_joint_telemetry_cycles > 1000000u ||
        c.mastership_ttl_ms < ControlAuthorityManager::kMinLeaseTtlMs || c.mastership_ttl_ms > ControlAuthorityManager::kMaxLeaseTtlMs) return false;
    if (!std::filesystem::is_directory(c.packages_dir, ec) || ec) return false;
    if (!c.initial_model_id.empty()) {
        if (!IsSafeIpcId(c.initial_model_id)) return false;
        const auto pkg_yaml = c.packages_dir / (c.initial_model_id + ".yaml");
        if (!std::filesystem::is_regular_file(pkg_yaml, ec) || ec) return false;
    }
    return c.data_root.empty() || (planning::IsSafeCatalogId(c.session_id) && planning::IsSafeCatalogId(c.operator_id));
}
bool CheckReadyFileFree(const std::filesystem::path& ready_file) {
    if (ready_file.empty()) return true;
    std::error_code ec;
    auto tmp = ready_file; tmp += ".tmp";
    return !ready_file.filename().empty() && !std::filesystem::exists(ready_file, ec) && !ec &&
           !std::filesystem::exists(tmp, ec) && !ec;
}
bool WriteStagedReadyFile(const std::filesystem::path& ready_file, const std::string& rep_ep,
                          const std::string& pub_ep, const std::string& session_id, std::filesystem::path& out_tmp) {
    out_tmp.clear();
    std::error_code ec;
    if (const auto parent = ready_file.parent_path(); !parent.empty()) {
        std::filesystem::create_directories(parent, ec);
        if (ec || !std::filesystem::is_directory(parent, ec)) return false;
    }
    if (!CheckReadyFileFree(ready_file)) return false;
    auto tmp_path = ready_file; tmp_path += ".tmp";
    const std::string body = nlohmann::json{
        {"schema_version", "daemon-ready/0.1"}, {"rep_endpoint", rep_ep},
        {"pub_endpoint", pub_ep}, {"session_id", session_id}, {"pid", CurrentProcessId()}}
        .dump(2, ' ', false, nlohmann::json::error_handler_t::replace) + '\n';
    if (!detail::StageExclusiveTempFile(tmp_path, body)) { return false; } out_tmp = std::move(tmp_path); return true;
}
bool IsActiveJob(jobs::JobState s) noexcept {
    return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING ||
           s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING;
}
}  // namespace

const char* ToString(DaemonStatus status) noexcept {
    static const char* const kNames[] = {"OK", "INVALID_CONFIG", "ALREADY_RUNNING", "BIND_FAILED",
                                         "WORKER_FAILED", "READY_FILE_ERROR", "LOG_ERROR"};
    return static_cast<unsigned>(status) < 7u ? kNames[static_cast<unsigned>(status)] : "UNKNOWN";
}

ControllerDaemonHost::ControllerDaemonHost(ControllerDaemonConfig cfg) : cfg_(std::move(cfg)) {}
ControllerDaemonHost::~ControllerDaemonHost() noexcept { (void)Stop(); }

std::string ControllerDaemonHost::BoundRepEndpoint() const {
    std::lock_guard<std::mutex> lk(state_mtx_);
    return bound_rep_;
}
std::string ControllerDaemonHost::BoundPubEndpoint() const {
    std::lock_guard<std::mutex> lk(state_mtx_);
    return bound_pub_;
}
std::wstring ControllerDaemonHost::BoundTeachingPipeName() const { std::lock_guard<std::mutex> lk(state_mtx_); return bound_teaching_pipe_; }
TeachingBootSnapshot ControllerDaemonHost::TeachingBootState() const { std::lock_guard<std::mutex> lk(state_mtx_); return teaching_boot_; }
bool ControllerDaemonHost::AttachTeachingSafetyInterlock(exec::TeachingSafetyInterlock* interlock) noexcept { try { std::lock_guard<std::mutex> lk(state_mtx_); if (active_session_) return false; teaching_interlock_ = interlock; return true; } catch (...) { return false; } }

void ControllerDaemonHost::TeardownFailedInit() noexcept {
    active_teach_sess_.clear(); StepTeachingInterlock(true);
    if (!detail::CloseTeachingEndpointOnOwner(teaching_ep_, teaching_ep_faulted_, teaching_ep_draining_, state_mtx_, bound_teaching_pipe_, teaching_boot_)) log_faulted_ = true;
    try { if (server_) server_->Stop(); } catch (...) { log_faulted_ = true; }
    if (dispatcher_) { dispatcher_->SetCellContext(nullptr); dispatcher_->SetWeldCoordinator(nullptr); }
    server_.reset(); dispatcher_.reset(); cell_ctx_.reset(); weld_coord_.reset(); jobs_.reset(); runner_.reset(); fb_port_.StopWorker();
    try { if (d2_logger_) d2_logger_->Close(); } catch (...) { log_faulted_ = true; } d2_logger_.reset();
    try { if (d1_logger_) d1_logger_->Close(); } catch (...) { log_faulted_ = true; } d1_logger_.reset();
    try { if (logger_ && logger_->IsOpen() && logger_->CloseSession() != dataplane::LogStatus::OK) log_faulted_ = true; } catch (...) { log_faulted_ = true; } logger_.reset();
    try { std::lock_guard<std::mutex> lk(state_mtx_); bound_rep_.clear(); bound_pub_.clear(); } catch (...) {}
}

DaemonStatus ControllerDaemonHost::InitializeOnOwnerThread() {
    bool init_ok = false; struct InitFailG { ControllerDaemonHost* h; bool* ok; ~InitFailG() noexcept { if (!*ok) h->StepTeachingInterlock(true); } } ifg{this, &init_ok}; teaching_ep_faulted_ = false; teaching_ep_draining_ = false; early_stop_aborted_ = false; configured_auth_ok_ = false; active_teach_sess_.clear(); teach_disc_seq_ = 0ULL; completed_cycles_.store(0ULL, std::memory_order_release);
    { std::lock_guard<std::mutex> lk(state_mtx_); bound_rep_.clear(); bound_pub_.clear(); bound_teaching_pipe_.clear(); teaching_boot_ = {}; teaching_boot_.requested = cfg_.enable_ai_teaching_sim; }
    if (!ValidateDaemonConfig(cfg_)) return DaemonStatus::INVALID_CONFIG;
    const bool strict_auth = cfg_.require_mastership || ControlAuthorityManager::IsStrictEnvEnabled() || cfg_.enable_ai_teaching_sim;
    TeachingBootSnapshot boot_snap{}; std::wstring planned_pipe;
    const bool boot_pre_ok = detail::EvaluateTeachingBootPrecheck(cfg_, strict_auth, boot_snap, planned_pipe);
    { std::lock_guard<std::mutex> lk(state_mtx_); teaching_boot_ = boot_snap; } if (!boot_pre_ok) return DaemonStatus::INVALID_CONFIG;
    if (!CheckReadyFileFree(cfg_.ready_file)) return DaemonStatus::READY_FILE_ERROR;
    logger_.reset();
    d1_logger_.reset();
    d2_logger_.reset();
    last_d1_ts_ns_ = 0ULL;
    last_d2_ft_count_ = 0ULL;
    if (!cfg_.data_root.empty()) {
        logger_ = std::make_unique<dataplane::SessionEventLogger>(cfg_.data_root);
        const std::string init_pkg = cfg_.initial_model_id.empty() ? "unconfigured" : cfg_.initial_model_id;
        if (logger_->OpenSession({cfg_.session_id, init_pkg, "welding_torch", cfg_.operator_id, "", 0, true}) !=
            dataplane::LogStatus::OK) { logger_.reset(); return DaemonStatus::LOG_ERROR; }
        dataplane::DiskGuardConfig dg_cfg{};
        dg_cfg.d1_decimation_stride = cfg_.d1_decimation_stride;
        d1_logger_ = std::make_unique<dataplane::JointStateLogger>(logger_->SessionDir(), dg_cfg, cfg_.disk_probe_fn);
        d2_logger_ = std::make_unique<dataplane::ForceTorqueLogger>(logger_->SessionDir());
        (void)d1_logger_->RefreshDiskHealth();
    }
    if (!fb_port_.StartWorker()) { TeardownFailedInit(); return DaemonStatus::WORKER_FAILED; }
    weld_port_.SetIgnitionDelayNs(2000000ULL);
    weld_port_.SetGasPressureOk(true);
    weld_port_.SetPowerSourceFault(false);
    weld_port_.SetSimulatedArcLoss(false);
    weld_port_.SetForceArcContactorWelded(false);
    weld_port_.SetStaleFeedbackLagNs(0ULL);
    runner_ = std::make_unique<jobs::MotionSimRunner>(fb_port_, logger_.get(), cfg_.jog_watchdog_ns);
    jobs_ = std::make_unique<jobs::JobManager>(*runner_);
    const IpcWorkspaceConfig ws_cfg{cfg_.packages_dir, cfg_.jobs_dir, cfg_.tools_dir};
    weld_coord_ = std::make_unique<WeldWorkflowCoordinator>(*runner_, *jobs_, weld_port_, ws_cfg, logger_.get());
    cell_ctx_ = std::make_unique<CellSharedContext>(*runner_, *jobs_, weld_coord_.get(), ws_cfg, ResolvePerceptionEndpoint(cfg_.perception_rep_endpoint), logger_.get(), cfg_.perception_timeout_ms, d1_logger_.get(), cfg_.session_id, true, &weld_port_);
    { RoleAuthStore sa{}; sa.SetRequireConfiguredAuth(true); RoleAuthSource asrc = RoleAuthSource::NONE; configured_auth_ok_ = (cell_ctx_ && sa.VerifyRolePasscode(cell_ctx_->ToolsRoot(), AuthRole::EXPERT, "", asrc) == RoleAuthStatus::INVALID_CREDENTIALS && asrc == RoleAuthSource::NONE); }
    if (cfg_.enable_ai_teaching_sim) {
        if (!cell_ctx_->NabotWeldMod()) { boot_snap.configured_auth_verified = false; boot_snap.reject_reason = TeachingBootRejectReason::AUTH_CONFIG_CORRUPT; { std::lock_guard<std::mutex> lk(state_mtx_); teaching_boot_ = boot_snap; } TeardownFailedInit(); return DaemonStatus::INVALID_CONFIG; }
        cell_ctx_->NabotWeldMod()->AuthStore().SetRequireConfiguredAuth(true);
    }
    dispatcher_ = std::make_unique<IpcDispatcher>(*runner_, *jobs_, ws_cfg, logger_.get(), cfg_.hmi_session_verifier_fn);
    dispatcher_->SetBackendDescriptor(cfg_.backend_desc);
    dispatcher_->SetWeldCoordinator(weld_coord_.get()); dispatcher_->SetCellContext(cell_ctx_.get());
    // Temporarily run internal startup model load in compat mode so --require-mastership still boots --initial-model cleanly.
    dispatcher_->SetControlAuthorityPolicy({ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED, cfg_.mastership_ttl_ms});
    fb_port_.SetHardwareEstop(false);
    fb_port_.SetHardwareServoFault(false);
    pin_estop_latched_ = false; pin_fault_latched_ = false; log_faulted_ = false;
    if (!cfg_.initial_model_id.empty()) {
        const std::string init_req = nlohmann::json{
            {"schema_version", "ipc/1.0"}, {"type", "SELECT_ROBOT_MODEL"},
            {"correlation_id", "daemon-init-model"}, {"ts_ms", 1},
            {"payload", {{"model_id", cfg_.initial_model_id}}}}
            .dump();
        const auto init_rep = nlohmann::json::parse(dispatcher_->HandleRawRequest(init_req), nullptr, false);
        if (init_rep.is_discarded() || init_rep.value("type", "") != "SELECT_ROBOT_MODEL_ACK" || !runner_->IsConfigured()) {
            const bool is_log_err = !init_rep.is_discarded() && init_rep.contains("payload") &&
                                    init_rep["payload"].is_object() && init_rep["payload"].value("error_code", "") == "LOG_ERROR";
            TeardownFailedInit();
            return is_log_err ? DaemonStatus::LOG_ERROR : DaemonStatus::INVALID_CONFIG;
        }
        if (!SyncD1WithRecentEvents(0ULL)) {
            TeardownFailedInit();
            return DaemonStatus::LOG_ERROR;
        }
    }
    dispatcher_->SetControlAuthorityPolicy({strict_auth ? ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED : ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED, cfg_.mastership_ttl_ms});
    server_ = std::make_unique<ZmqIpcServer>(*dispatcher_);
    if (!server_->Start(cfg_.rep_endpoint, cfg_.pub_endpoint)) { TeardownFailedInit(); return DaemonStatus::BIND_FAILED; }
    std::string rep_ep = server_->BoundRepEndpoint(), pub_ep = server_->BoundPubEndpoint();
    auto cancel_init = [&]() noexcept { if (!detail::CloseTeachingEndpointOnOwner(teaching_ep_, teaching_ep_faulted_, teaching_ep_draining_, state_mtx_, bound_teaching_pipe_, boot_snap)) log_faulted_ = true; try { std::lock_guard<std::mutex> lk(state_mtx_); teaching_boot_ = boot_snap; } catch (...) {} early_stop_aborted_ = true; return DaemonStatus::OK; };
    if (cfg_.enable_ai_teaching_sim) {
        if (!logger_ || !logger_->IsOpen()) { TeardownFailedInit(); return DaemonStatus::LOG_ERROR; }
        auto sync_d1 = +[](void* c, uint64_t d3_b) noexcept -> bool { return static_cast<ControllerDaemonHost*>(c)->SyncD1WithRecentEvents(d3_b, false); };
        auto teach_h = [this, sync_d1](const TeachingPeerIdentity& p, std::string_view r, std::string& rep) noexcept -> bool { if (IsStopRequested()) return false; if (!active_teach_sess_.empty() && active_teach_sess_ != p.session_id && teaching_interlock_) { (void)teaching_interlock_->NotifyTeachingSessionDisconnected(active_teach_sess_, logger_ ? logger_->NowNs() : 0ULL, "TEACHING_SESSION_SUPERSEDED"); } try { active_teach_sess_.assign(p.session_id.data(), p.session_id.size()); } catch (...) { return false; } const bool ok = detail::DispatchTeachingRequestAudited(dispatcher_.get(), logger_.get(), weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL, sync_d1, this, teaching_ep_draining_, teaching_ep_faulted_, log_faulted_, stop_requested_, p, r, rep); if (!ok) { if (!active_teach_sess_.empty() && teaching_interlock_) (void)teaching_interlock_->NotifyTeachingSessionDisconnected(active_teach_sess_, logger_ ? logger_->NowNs() : 0ULL, "TEACHING_SESSION_DISCONNECTED"); active_teach_sess_.clear(); ++teach_disc_seq_; } return ok; };
        const DaemonStatus act_st = detail::ActivateTeachingEndpointOnOwner(cfg_, cell_ctx_->NabotWeldMod()->AuthStore(), cell_ctx_->ToolsRoot(), rep_ep, pub_ep, stop_requested_, std::move(teach_h), teaching_ep_, boot_snap, early_stop_aborted_);
        if (act_st != DaemonStatus::OK) { { std::lock_guard<std::mutex> lk(state_mtx_); teaching_boot_ = boot_snap; } TeardownFailedInit(); return act_st; }
        if (early_stop_aborted_ || IsStopRequested()) return cancel_init();
    }
    if (cfg_.external_stop_flag && cfg_.external_stop_flag->load(std::memory_order_acquire)) return cancel_init();
    std::wstring final_pipe = boot_snap.restricted_endpoint_bound ? std::move(planned_pipe) : std::wstring{}; std::filesystem::path staged_tmp;
    if (!cfg_.ready_file.empty() && !WriteStagedReadyFile(cfg_.ready_file, rep_ep, pub_ep, cfg_.session_id, staged_tmp)) { TeardownFailedInit(); return DaemonStatus::READY_FILE_ERROR; }
    bool commit_aborted = false, publish_ok = true;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        if ((cfg_.enable_ai_teaching_sim && IsStopRequested()) || (cfg_.external_stop_flag && cfg_.external_stop_flag->load(std::memory_order_acquire))) { commit_aborted = true; }
        else { if (!staged_tmp.empty()) publish_ok = detail::PublishStagedTempNoReplace(staged_tmp, cfg_.ready_file); if (publish_ok) { bound_rep_ = std::move(rep_ep); bound_pub_ = std::move(pub_ep); teaching_boot_ = boot_snap; bound_teaching_pipe_ = std::move(final_pipe); running_.store(true, std::memory_order_release); } }
    }
    if (commit_aborted) { if (!staged_tmp.empty()) { std::error_code ec; std::filesystem::remove(staged_tmp, ec); } return cancel_init(); }
    if (!publish_ok) { TeardownFailedInit(); return DaemonStatus::READY_FILE_ERROR; }
    init_ok = true; PollSimPins(); StepTeachingInterlock(false); return DaemonStatus::OK;
}

void ControllerDaemonHost::StepTeachingInterlock(bool shutting_down) noexcept {
    if (!teaching_interlock_) return;
    const uint64_t ts = logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
    if (shutting_down) { (void)teaching_interlock_->OnDaemonShutdown(ts); return; }
    try {
        exec::TeachingSafetySignalSnapshot s{}; s.now_monotonic_ns = ts; const auto io_s = (runner_ && runner_->IsConfigured()) ? runner_->ReadIoState() : fb_port_.ReadIoSnapshot(); const auto rs = runner_ ? runner_->State() : jobs::RunnerState::UNCONFIGURED;
        s.estop_active = pin_estop_latched_ || io_s.estop_active || ((io_s.status_flags & RT_STATUS_ESTOP) != 0u) || (rs == jobs::RunnerState::FAULT_LATCHED && runner_->LastViolationCode() == RT_V_ESTOP);
        const auto osn = cell_ctx_ ? cell_ctx_->Orchestrator().Snapshot() : exec::OrchestratorSnapshot{}; const bool w_flt = weld_coord_ && (weld_coord_->IsWeldFaultLatched() || weld_coord_->IsD3LogFaulted() || weld_coord_->ProcessController().LastFeedback().power_source_fault);
        s.safety_fault_active = pin_fault_latched_ || io_s.drive_fault_active || io_s.drive_fault_pin_active || io_s.drive_fault_latched || (rs == jobs::RunnerState::FAULT_LATCHED) || w_flt || (cell_ctx_ && osn.state == exec::OrchestratorState::FAULTED) || log_faulted_;
        const bool w_arc = weld_coord_ && (weld_coord_->ProcessController().LastCommand().arc_enable_cmd || weld_coord_->ProcessController().LastFeedback().arc_established || (!weld_coord_->ProcessController().IsDryRunActive() && weld_coord_->ProcessController().State() != welding::WeldState::IDLE && weld_coord_->ProcessController().State() != welding::WeldState::FAULT_LATCHED));
        s.live_arc_active = w_arc || (cell_ctx_ && (osn.arc_enable_cmd || (!osn.dry_run && osn.weld_state != welding::WeldState::IDLE && osn.weld_state != welding::WeldState::FAULT_LATCHED)));
        s.active_motion = (rs == jobs::RunnerState::JOGGING || rs == jobs::RunnerState::TRAJECTORY_ACTIVE || rs == jobs::RunnerState::STOPPING_HOLD || rs == jobs::RunnerState::HOMING) || (jobs_ && IsActiveJob(jobs_->State())) || (cell_ctx_ && (cell_ctx_->IsBurstSteppingActive() || cell_ctx_->IsVlaStreamActive()));
        s.audit_available = !log_faulted_ && (!weld_coord_ || !weld_coord_->IsD3LogFaulted()) && (logger_ != nullptr && logger_->IsOpen()); s.operation_mode_is_t1 = (runner_ != nullptr && runner_->Mode() == jobs::OperationMode::MANUAL_T1);
        if (dispatcher_) { const auto asn = dispatcher_->ControlAuthority().Snapshot(); s.strict_mastership_enforced = asn.mastership_strict_mode; s.mastership_active = asn.mastership_active; s.mastership_epoch = asn.mastership_epoch; s.expiry_count = asn.expiry_count; s.takeover_count = asn.takeover_count; s.mastership_owner_client_id = asn.client_id; s.transition_hint = exec::ParseTeachingAuthorityTransitionHint(asn.last_transition_reason); if (!asn.mastership_active && (s.transition_hint == exec::TeachingAuthorityTransitionHint::ACQUIRED || s.transition_hint == exec::TeachingAuthorityTransitionHint::RENEWED)) s.transition_hint = exec::TeachingAuthorityTransitionHint::EXPIRED; s.hmi_session_connected = (s.transition_hint != exec::TeachingAuthorityTransitionHint::HMI_DISCONNECTED); }
        const auto* nw = cell_ctx_ ? cell_ctx_->NabotWeldMod() : nullptr; std::error_code aec;
        const bool has_auth_cfg = (configured_auth_ok_ && nw != nullptr && cell_ctx_ != nullptr && std::filesystem::is_regular_file(cell_ctx_->ToolsRoot() / RoleAuthStore::kConfigSubdir / RoleAuthStore::kConfigFileName, aec) && !aec);
        s.role_is_expert = (nw != nullptr && nw->UserRole() == ControllerUserRole::EXPERT); s.configured_auth_active = has_auth_cfg;
        s.teaching_endpoint_online = (teaching_ep_ != nullptr && !teaching_ep_faulted_ && !teaching_ep_draining_); s.teaching_endpoint_faulted = teaching_ep_faulted_; s.teaching_disconnect_seq = teach_disc_seq_; s.active_teaching_session_id = active_teach_sess_;
        (void)teaching_interlock_->EvaluateCycle(s);
    } catch (...) {}
}

void ControllerDaemonHost::PollSimPins() noexcept {
    if (cfg_.sim_pin_dir.empty()) return;
    std::error_code ec;
    const bool assert_on = std::filesystem::exists(cfg_.sim_pin_dir / "estop_assert", ec) && !ec;
    const bool release_on = std::filesystem::exists(cfg_.sim_pin_dir / "estop_release", ec) && !ec;
    if (assert_on && !release_on && !pin_estop_latched_) { fb_port_.SetHardwareEstop(true); pin_estop_latched_ = true; }
    else if (release_on && pin_estop_latched_) { fb_port_.SetHardwareEstop(false); pin_estop_latched_ = false; }
    const bool flt_on = std::filesystem::exists(cfg_.sim_pin_dir / "fault_assert", ec) && !ec;
    const bool flt_rel = std::filesystem::exists(cfg_.sim_pin_dir / "fault_release", ec) && !ec;
    if (flt_on && !flt_rel && !pin_fault_latched_) { fb_port_.SetHardwareServoFault(true); pin_fault_latched_ = true; }
    else if (flt_rel && pin_fault_latched_) { fb_port_.SetHardwareServoFault(false); pin_fault_latched_ = false; }
    const bool w_arc_loss = std::filesystem::exists(cfg_.sim_pin_dir / "weld_arc_loss", ec) && !ec;
    const bool w_arc_rel = std::filesystem::exists(cfg_.sim_pin_dir / "weld_arc_release", ec) && !ec;
    const bool w_gas_loss = std::filesystem::exists(cfg_.sim_pin_dir / "weld_gas_loss", ec) && !ec;
    const bool w_gas_rel = std::filesystem::exists(cfg_.sim_pin_dir / "weld_gas_release", ec) && !ec;
    const bool w_clr = std::filesystem::exists(cfg_.sim_pin_dir / "weld_fault_clear", ec) && !ec;
    weld_port_.SetSimulatedArcLoss(w_arc_loss && !w_arc_rel && !w_clr);
    weld_port_.SetGasPressureOk(!w_gas_loss || w_gas_rel || w_clr);
}

bool ControllerDaemonHost::AppendD1Sample(uint64_t ts_hint_ns) noexcept {
    try {
        if (!runner_ || !runner_->IsConfigured() || !d1_logger_) return true;
        const auto io_s = runner_->ReadIoState();
        last_d1_ts_ns_ = std::max(last_d1_ts_ns_, d1_logger_->Health().last_d1_ts_ns);
        const uint64_t raw_ts = std::max<uint64_t>(
            1ULL, ts_hint_ns > 0ULL ? ts_hint_ns : (logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs()));
        last_d1_ts_ns_ = std::max(last_d1_ts_ns_, raw_ts);
        uint8_t verd = (io_s.safety_verdict <= 3u) ? io_s.safety_verdict : static_cast<uint8_t>(3u);
        uint16_t vcode = io_s.violation_code;
        if (runner_->State() == jobs::RunnerState::FAULT_LATCHED) {
            if (verd < 2u) verd = 2u;  // RT_VERDICT_REJECT (never log false-safe ACCEPT/CLAMP while FAULT_LATCHED)
            if (vcode == 0u) vcode = runner_->LastViolationCode();
        }
        const auto q_cur = runner_->CurrentJointPositions();
        const auto q11 = runner_->CurrentAllJointPositions();
        const auto cmd_q11 = runner_->LastCommandedJointPositions11();
        const std::array<double, 6> cmd_q6{cmd_q11[0], cmd_q11[1], cmd_q11[2], cmd_q11[3], cmd_q11[4], cmd_q11[5]};
        const auto& pkg = runner_->Package();
        const dataplane::JointStateRecord d1_rec{
            last_d1_ts_ns_, io_s.last_feedback_seq, q_cur, runner_->CurrentJointVelocities(), cmd_q6, verd, vcode,
            static_cast<uint8_t>(std::clamp(pkg.safety.num_joints, 3, 11)),
            planning::ComputeJointKindMask11(pkg), q11, runner_->CurrentAllJointVelocities(), cmd_q11};
        return d1_logger_->AppendSample(d1_rec) == dataplane::LogStatus::OK;
    } catch (...) {
        return false;
    }
}

bool ControllerDaemonHost::AppendD2SampleIfVlaFt(uint64_t ts_ns) noexcept {
    try {
        if (!d2_logger_ || !cell_ctx_ || !cell_ctx_->VlaMod()) return true;
        const auto& eng = cell_ctx_->VlaMod()->Engine();
        if (!eng.HasFtSource()) return true;
        const uint64_t ft_cnt = eng.FtSampleCount();
        if (ft_cnt == 0ULL || ft_cnt == last_d2_ft_count_) return true;
        if (d1_logger_) {
            const auto d1_h = d1_logger_->Health();
            if (!d1_h.disk_probe_valid || d1_h.d1_shedding_active) {
                last_d2_ft_count_ = ft_cnt;
                return true;
            }
        }
        const uint64_t stamp = std::max<uint64_t>(
            1ULL, (ts_ns > 0ULL) ? ts_ns : (logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs()));
        const auto rec = dataplane::ForceTorqueLogger::FromAbiFeedback(eng.LastFtFeedback(), stamp, eng.FtWrenchFrameName());
        if (d2_logger_->AppendSample(rec) != dataplane::LogStatus::OK) return false;
        last_d2_ft_count_ = ft_cnt;
        return true;
    } catch (...) {
        return false;
    }
}

bool ControllerDaemonHost::SyncD1WithRecentEvents(uint64_t d3_before, bool write_fallback, uint64_t fallback_ts_ns) noexcept {
    if (!runner_ || !runner_->IsConfigured() || !d1_logger_) {
        if (logger_) (void)logger_->DrainRecentEventTs(nullptr, 0u);
        return true;
    }
    uint64_t evs[18]{};
    std::size_t n = logger_ ? logger_->DrainRecentEventTs(evs, 16u) : 0u;
    const uint64_t d3_after = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
    if (d3_after > d3_before && n < 18u) evs[n++] = d3_after;
    if (n == 0u) return write_fallback ? AppendD1Sample(fallback_ts_ns) : true;
    std::sort(evs, evs + n);
    bool wrote_any = false;
    for (std::size_t i = 0; i < n; ++i) {
        if (evs[i] == 0ULL || (!write_fallback && evs[i] <= last_d1_ts_ns_)) continue;
        const bool is_last = (i + 1u == n);
        const bool gap_exceeded = (evs[i] > last_d1_ts_ns_) && ((evs[i] - last_d1_ts_ns_) > 200000ULL);
        if (!wrote_any || is_last || gap_exceeded) {
            if (!AppendD1Sample(evs[i])) return false;
            wrote_any = true;
        }
    }
    return (wrote_any || !write_fallback) ? true : AppendD1Sample(fallback_ts_ns);
}

void ControllerDaemonHost::RunCoordinatorLoop() {
    using Clock = std::chrono::steady_clock;
    const uint64_t tick_ns = static_cast<uint64_t>(cfg_.cycle_sleep_us) * 1000ULL;
    const auto t_start = Clock::now();
    auto last_tick = t_start;
    uint64_t hb_seq = 0, joint_pub_seq = 0, cycles = 0;

    auto* pos_coord_ = cell_ctx_ ? cell_ctx_->Positioner() : nullptr; auto* seam_coord_ = cell_ctx_ ? cell_ctx_->Seam() : nullptr;
    while (!IsStopRequested()) {
        if (cfg_.max_runtime_ms > 0ULL) {
            const auto elapsed_ms = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t_start).count());
            if (elapsed_ms >= cfg_.max_runtime_ms) break;
        }
        if (!cfg_.stop_file.empty()) {
            std::error_code ec;
            if (std::filesystem::exists(cfg_.stop_file, ec) && !ec) break;
        }
        PollSimPins(); StepTeachingInterlock(false);
        for (int burst = 0; burst < 8 && !IsStopRequested(); ++burst) {
            if (logger_) (void)logger_->DrainRecentEventTs(nullptr, 0u);
            const uint64_t pre_poll_ts = logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
            const uint64_t d3_before = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
            if (!server_->PollOnce(burst == 0 ? 1 : 0)) break;
            const uint64_t post_poll_ts = logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
            if (runner_ && runner_->IsConfigured() && post_poll_ts > pre_poll_ts + 500000ULL) {
                for (uint64_t t = std::max(last_d1_ts_ns_, pre_poll_ts), c = 0; t < post_poll_ts && c < 1200ULL; t += 500000ULL, ++c)
                    if (!AppendD1Sample(t)) { log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break; }
                if (log_faulted_) break;
            }
            if (runner_ && runner_->IsConfigured() && cell_ctx_ && weld_coord_ && (cell_ctx_->IsBurstSteppingActive() || weld_coord_->HasActiveBurstD3())) {
                const uint64_t sim_now = runner_->CurrentTimeNs();
                if (weld_coord_->RecordBurstWeldSample(cell_ctx_->Orchestrator().Snapshot(), cell_ctx_->Orchestrator().ActiveRecipe(),
                                                       weld_port_.ReadProcessFeedback(sim_now), sim_now, false, post_poll_ts) != dataplane::LogStatus::OK) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
            }
            // Sync D1 sample with every event timestamp emitted during PollOnce (keeps D1/D3/D7/D8/D9/D10 skew < 1 ms)
            if (!SyncD1WithRecentEvents(d3_before)) { log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break; }
            StepTeachingInterlock(false);
        }
        if (IsStopRequested()) break;
        if (teaching_ep_ && !teaching_ep_faulted_) {
            struct EpCtx { TeachingRestrictedEndpoint* ep; std::string* sess; uint64_t* seq; exec::TeachingSafetyInterlock* il; uint64_t ts; } ep_ctx{teaching_ep_.get(), &active_teach_sess_, &teach_disc_seq_, teaching_interlock_, logger_ ? logger_->NowNs() : 0ULL}; bool act = false, stp = false, flt = false;
            detail::PumpTeachingDefaultBurst(+[](void* c) noexcept { auto* x = static_cast<EpCtx*>(c); const auto r = x->ep->PollOnce(); if (r == TeachingPollResult::REJECTED || r == TeachingPollResult::STOPPING || r == TeachingPollResult::STOPPED || r == TeachingPollResult::FAULT) { if (!x->sess->empty() && x->il) (void)x->il->NotifyTeachingSessionDisconnected(*x->sess, x->ts, "TEACHING_SESSION_DISCONNECTED", r == TeachingPollResult::FAULT); x->sess->clear(); ++(*x->seq); } return r; }, &ep_ctx, +[](void* c) noexcept { static_cast<EpCtx*>(c)->ep->RequestStop(); }, teaching_ep_draining_, act, stp, flt);
            if (flt || stp) { if (flt) { teaching_ep_faulted_ = true; } else { teaching_ep_.reset(); } try { std::lock_guard<std::mutex> lk(state_mtx_); bound_teaching_pipe_.clear(); teaching_boot_.restricted_endpoint_bound = false; if (flt) teaching_boot_.reject_reason = TeachingBootRejectReason::RESTRICTED_BIND_FAILED; } catch (...) {} }
        } StepTeachingInterlock(false);
        if (IsStopRequested()) break;
        {
            if (logger_) (void)logger_->DrainRecentEventTs(nullptr, 0u);
            const uint64_t d3_pre_auth = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
            bool auth_audit_ok = true;
            (void)dispatcher_->CheckMastershipExpiry(&auth_audit_ok);
            if (!auth_audit_ok || !SyncD1WithRecentEvents(d3_pre_auth, false)) { log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break; }
            if (const char* apfx = dispatcher_->ConsumeAuthorityPubBroadcastPrefix(); apfx != nullptr)
                (void)server_->PublishStatusSnapshot(std::string(apfx) + std::to_string(++weld_pub_seq_));
            StepTeachingInterlock(false);
        }
        if (weld_coord_ && weld_coord_->ConsumePubBroadcastNeeded()) {
            dispatcher_->ArmNextStatusAsWeldStatePub(true);
            (void)server_->PublishStatusSnapshot("evt-weld-" + std::to_string(++weld_pub_seq_));
            dispatcher_->ArmNextStatusAsWeldStatePub(false);
        }
        const auto now = Clock::now();
        const uint64_t dt_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(now - last_tick).count());
        const uint64_t due = (dt_ns >= tick_ns) ? std::min<uint64_t>(64ULL, dt_ns / tick_ns) : 0ULL;
        if (due > 0ULL) {
            last_tick += std::chrono::nanoseconds(due * tick_ns);
            if (now - last_tick > std::chrono::milliseconds(100)) last_tick = now;
            PollSimPins(); StepTeachingInterlock(false);
        }
        for (uint64_t s = 0; s < due; ++s) {
            if (logger_) (void)logger_->DrainRecentEventTs(nullptr, 0u);
            const uint64_t pre_step_ts = logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
            const uint64_t d3_before = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
            bool auth_ok = true;
            (void)dispatcher_->CheckMastershipExpiry(&auth_ok);
            if (!auth_ok) { log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break; }
            if (const char* apfx = dispatcher_->ConsumeAuthorityPubBroadcastPrefix(); apfx != nullptr)
                (void)server_->PublishStatusSnapshot(std::string(apfx) + std::to_string(++weld_pub_seq_));
            StepTeachingInterlock(false);
            const bool burst_step = runner_->IsConfigured() && cell_ctx_ && cell_ctx_->IsBurstSteppingActive();
            if (burst_step) {
                const auto prev_rs = runner_->State();
                const auto prev_snap = cell_ctx_->Orchestrator().Snapshot();
                if (!cell_ctx_->StepOrchestratorCycle()) { log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break; }
                const auto cur_snap = cell_ctx_->Orchestrator().Snapshot();
                if (runner_->State() != prev_rs || cur_snap.state != prev_snap.state)
                    (void)server_->PublishStatusSnapshot("evt-burst-" + std::to_string(++weld_pub_seq_));
                if (!SyncD1WithRecentEvents(d3_before, true, pre_step_ts)) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
                if (weld_coord_) {
                    const uint64_t sim_now = runner_->CurrentTimeNs();
                    const bool bchg = (cur_snap.state != prev_snap.state) || (cur_snap.arc_enable_cmd != prev_snap.arc_enable_cmd) ||
                                      (cur_snap.postflow_gas_active != prev_snap.postflow_gas_active);
                    const uint64_t d3_pre_b = weld_coord_->LastD3LogTsNs();
                    if (weld_coord_->RecordBurstWeldSample(cur_snap, cell_ctx_->Orchestrator().ActiveRecipe(),
                                                           weld_port_.ReadProcessFeedback(sim_now), sim_now, bchg, last_d1_ts_ns_) != dataplane::LogStatus::OK ||
                        !SyncD1WithRecentEvents(d3_pre_b, false)) {
                        log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                    }
                }
            } else {
                if (runner_->IsConfigured() && (!weld_coord_ || !weld_coord_->IsHoldingMotionForSeamEnd()) &&
                    server_->StepControllerCycle() == jobs::JobStatus::LOG_ERROR) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
                if (!SyncD1WithRecentEvents(d3_before, true, pre_step_ts)) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
                if (!AppendD2SampleIfVlaFt(last_d1_ts_ns_)) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
            }
            if (runner_->IsConfigured() && pos_coord_ && !burst_step) {
                const uint64_t d3_pre_p = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
                if (pos_coord_->StepRtcpJobCycle() != dataplane::LogStatus::OK || !SyncD1WithRecentEvents(d3_pre_p, false)) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
            }
            if (runner_->IsConfigured() && weld_coord_ && !burst_step) {
                const uint64_t d3_pre_w = weld_coord_->LastD3LogTsNs();
                if (weld_coord_->StepWeldCycle(last_d1_ts_ns_) != dataplane::LogStatus::OK) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
                if (!SyncD1WithRecentEvents(d3_pre_w, false)) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
                if (weld_coord_->ConsumePubBroadcastNeeded()) {
                    dispatcher_->ArmNextStatusAsWeldStatePub(true);
                    (void)server_->PublishStatusSnapshot("evt-weld-" + std::to_string(++weld_pub_seq_));
                    dispatcher_->ArmNextStatusAsWeldStatePub(false);
                }
            }
            if (runner_->IsConfigured() && seam_coord_) {
                const bool will_poll = seam_coord_->WillPollPerceptionNextCycle(), was_online = seam_coord_->IsPerceptionOnline();
                const uint64_t pre_p_ts = logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
                if (will_poll && !AppendD1Sample(pre_p_ts)) { log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break; }
                bool polled_perc = false;
                const uint64_t d3_pre_s = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
                bool post_ok = (seam_coord_->StepTrackingCycle(cfg_.sim_pin_dir, polled_perc) == dataplane::LogStatus::OK);
                const uint64_t post_p_ts = logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
                if (post_ok && polled_perc && (seam_coord_->IsPerceptionOnline() || was_online)) {
                    for (uint64_t t = pre_p_ts + 500000ULL, n = 0; t < post_p_ts && n < 80u && post_ok; t += 500000ULL, ++n) post_ok = AppendD1Sample(t);
                    if (post_ok) post_ok = AppendD1Sample(post_p_ts);
                }
                if (!post_ok || !SyncD1WithRecentEvents(d3_pre_s, false)) {
                    log_faulted_ = true; stop_requested_.store(true, std::memory_order_release); break;
                }
            }
            if (cell_ctx_) cell_ctx_->PublishVlaTelemetryIfArmed();
            StepTeachingInterlock(false);
            ++cycles;
            completed_cycles_.store(cycles, std::memory_order_release);
            if (cfg_.pub_heartbeat_cycles > 0u && (cycles % cfg_.pub_heartbeat_cycles) == 0ULL) {
                (void)server_->PublishStatusSnapshot("hb-status-" + std::to_string(++hb_seq));
            }
            if (cfg_.pub_joint_telemetry_cycles > 0u && runner_ && runner_->IsConfigured() &&
                (cycles % cfg_.pub_joint_telemetry_cycles) == 0ULL) {
                if (server_->PublishJointTelemetrySnapshot("pub-joint-" + std::to_string(joint_pub_seq + 1ULL))) ++joint_pub_seq;
            }
        }
    }
    if (log_faulted_) StepTeachingInterlock(false);
}

DaemonStatus ControllerDaemonHost::ShutdownOnOwnerThread() noexcept {
    running_.store(false, std::memory_order_release); teaching_ep_draining_ = true; if (teaching_ep_) teaching_ep_->RequestStop();
    active_teach_sess_.clear(); StepTeachingInterlock(true);
    try {
        if (runner_ && jobs_ && server_ && runner_->IsConfigured()) {
            if (logger_) (void)logger_->DrainRecentEventTs(nullptr, 0u);
            uint64_t d3_b = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
            if (weld_coord_) weld_coord_->SafeStopOnShutdown(false);
            const bool had_burst = (cell_ctx_ && (cell_ctx_->IsBurstSteppingActive() || cell_ctx_->Orchestrator().Snapshot().state != exec::OrchestratorState::IDLE)) ||
                                   (weld_coord_ && weld_coord_->HasActiveBurstD3());
            if (cell_ctx_) cell_ctx_->SafeStopOnShutdown();
            if (had_burst && cell_ctx_ && weld_coord_) {
                const uint64_t sim_now = runner_->CurrentTimeNs();
                if (weld_coord_->RecordBurstWeldSample(cell_ctx_->Orchestrator().Snapshot(), cell_ctx_->Orchestrator().ActiveRecipe(),
                                                       weld_port_.ReadProcessFeedback(sim_now), sim_now, true, last_d1_ts_ns_) != dataplane::LogStatus::OK)
                    log_faulted_ = true;
            }
            if (cell_ctx_ && cell_ctx_->Positioner()) cell_ctx_->Positioner()->SafeStopOnShutdown();
            if (cell_ctx_ && cell_ctx_->Seam()) cell_ctx_->Seam()->SafeStopOnShutdown();
            if (IsActiveJob(jobs_->State())) {
                if (jobs_->StopJob("daemon_shutdown") == jobs::JobStatus::LOG_ERROR) log_faulted_ = true;
            } else if (runner_->State() != jobs::RunnerState::IDLE && runner_->State() != jobs::RunnerState::FAULT_LATCHED) {
                if (runner_->RequestHoldStop("daemon_shutdown") == jobs::MotionStatus::LOG_ERROR) log_faulted_ = true;
            }
            if (!SyncD1WithRecentEvents(d3_b, true, 0ULL)) log_faulted_ = true;
            PollSimPins();
            for (int i = 0; i < 2000 && ((runner_->State() != jobs::RunnerState::IDLE && runner_->State() != jobs::RunnerState::FAULT_LATCHED) ||
                                         (weld_coord_ && !weld_coord_->IsD3LogFaulted() &&
                                          weld_coord_->ProcessController().State() != welding::WeldState::IDLE &&
                                          weld_coord_->ProcessController().State() != welding::WeldState::FAULT_LATCHED)); ++i) {
                if (logger_) (void)logger_->DrainRecentEventTs(nullptr, 0u);
                const uint64_t pre_ts = logger_ ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
                d3_b = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
                if (server_->StepControllerCycle() == jobs::JobStatus::LOG_ERROR) log_faulted_ = true;
                if (!SyncD1WithRecentEvents(d3_b, true, pre_ts)) log_faulted_ = true;
                if (!AppendD2SampleIfVlaFt(last_d1_ts_ns_)) log_faulted_ = true;
                if (weld_coord_ && !weld_coord_->IsD3LogFaulted()) {
                    const uint64_t d3_pre_w = weld_coord_->LastD3LogTsNs();
                    if (weld_coord_->StepWeldCycle(last_d1_ts_ns_) != dataplane::LogStatus::OK) log_faulted_ = true;
                    if (!SyncD1WithRecentEvents(d3_pre_w, false)) log_faulted_ = true;
                }
            }
            d3_b = weld_coord_ ? weld_coord_->LastD3LogTsNs() : 0ULL;
            if (weld_coord_) {
                weld_coord_->SafeStopOnShutdown(true);
                if (weld_coord_->IsD3LogFaulted()) log_faulted_ = true;
            }
            if (!SyncD1WithRecentEvents(d3_b, false)) log_faulted_ = true;
        }
        if (weld_coord_) {
            if (!cfg_.data_root.empty() && weld_coord_->FinalizeSessionReport(cfg_.session_id) != dataplane::LogStatus::OK) {
                log_faulted_ = true;
            }
        }
        if (d2_logger_) d2_logger_->Close();
        if (d1_logger_) {
            (void)d1_logger_->RefreshDiskHealth();
            if (!cfg_.data_root.empty() && d1_logger_->WriteHealthReport(cfg_.session_id) != dataplane::LogStatus::OK) {
                log_faulted_ = true;
            }
            d1_logger_->Close();
        }
    } catch (...) { log_faulted_ = true; }
    TeardownFailedInit();
    return log_faulted_ ? DaemonStatus::LOG_ERROR : DaemonStatus::OK;
}

DaemonStatus ControllerDaemonHost::ExecuteOwnedLifecycle() {
    { std::lock_guard<std::mutex> lk(state_mtx_); owner_tid_ = std::this_thread::get_id(); }
    struct TidGuard { std::mutex& m; std::thread::id& t; ~TidGuard() noexcept { try { std::lock_guard<std::mutex> lk(m); t = {}; } catch (...) {} } } tg{state_mtx_, owner_tid_};
    DaemonStatus init_st = DaemonStatus::WORKER_FAILED;
    try { init_st = InitializeOnOwnerThread(); } catch (...) { TeardownFailedInit(); init_st = DaemonStatus::WORKER_FAILED; }
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        init_status_ = init_st; init_done_ = true;
    }
    init_cv_.notify_all();
    if (init_st != DaemonStatus::OK) return init_st;
    try { if (!early_stop_aborted_) RunCoordinatorLoop(); } catch (...) { log_faulted_ = true; }
    return ShutdownOnOwnerThread();
}

DaemonStatus ControllerDaemonHost::RunBlocking() {
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        if (active_session_) return DaemonStatus::ALREADY_RUNNING;
        active_session_ = true; init_done_ = false; session_done_ = false; ++session_gen_;
        if (finished_once_) stop_requested_.store(false, std::memory_order_release);
    }
    const DaemonStatus st = ExecuteOwnedLifecycle();
    {
        std::unique_lock<std::mutex> lk(state_mtx_);
        final_status_ = st; session_done_ = true; init_cv_.notify_all(); init_cv_.wait(lk, [this] { return stop_waiters_ == 0u; });
        active_session_ = false; finished_once_ = true;
    }
    init_cv_.notify_all();
    return st;
}

DaemonStatus ControllerDaemonHost::StartAsync() {
    std::unique_lock<std::mutex> lk(state_mtx_);
    if (active_session_) return DaemonStatus::ALREADY_RUNNING;
    active_session_ = true; init_done_ = false; start_waiting_ = true; session_done_ = false; const uint64_t my_gen = ++session_gen_;
    if (finished_once_) stop_requested_.store(false, std::memory_order_release);
    try {
        async_thread_ = std::thread([this]() {
            const DaemonStatus st = ExecuteOwnedLifecycle();
            std::lock_guard<std::mutex> glk(state_mtx_);
            final_status_ = st;
        });
    } catch (...) {
        start_waiting_ = false; session_done_ = true; active_session_ = false; final_status_ = DaemonStatus::WORKER_FAILED; init_cv_.notify_all();
        return DaemonStatus::WORKER_FAILED;
    }
    init_cv_.wait(lk, [this] { return init_done_; });
    const DaemonStatus st = init_status_; start_waiting_ = false; init_cv_.notify_all();
    if (st != DaemonStatus::OK) {
        if (async_thread_.joinable()) {
            std::thread failed_thr = std::move(async_thread_); lk.unlock(); failed_thr.join(); lk.lock();
            session_done_ = true; init_cv_.notify_all(); init_cv_.wait(lk, [this] { return stop_waiters_ == 0u; });
            active_session_ = false; finished_once_ = true; init_cv_.notify_all();
        } else { init_cv_.wait(lk, [this, my_gen] { return !active_session_ || session_gen_ != my_gen; }); }
    }
    return st;
}

DaemonStatus ControllerDaemonHost::Stop() noexcept {
    std::unique_lock<std::mutex> lk(state_mtx_);
    stop_requested_.store(true, std::memory_order_release);
    if (owner_tid_ == std::this_thread::get_id()) return final_status_;
    if (async_thread_.joinable()) {
        std::thread to_join = std::move(async_thread_); lk.unlock(); to_join.join(); lk.lock();
        const DaemonStatus st = final_status_; session_done_ = true; init_cv_.notify_all(); init_cv_.wait(lk, [this] { return !start_waiting_ && stop_waiters_ == 0u; });
        active_session_ = false; finished_once_ = true; init_cv_.notify_all(); return st;
    }
    if (active_session_ && !session_done_) { ++stop_waiters_; init_cv_.wait(lk, [this] { return session_done_; }); const DaemonStatus st = final_status_; if (--stop_waiters_ == 0u) { init_cv_.notify_all(); } return st; }
    return final_status_;
}

}  // namespace robotcontroller::ipc
