#include "robotcontroller/ipc/VlaStreamIpcModule.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/ipc/AutonomyTemplateIpcModule.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
namespace robotcontroller::ipc { namespace {
constexpr int64_t kMaxLanPullBytes = 65536;
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
bool ValidEndpoint(const std::string& ep) noexcept { if (ep.empty() || ep.size() > 128u || (ep.compare(0, 6, "tcp://") != 0 && ep.compare(0, 9, "inproc://") != 0)) return false; for (unsigned char c : ep) if (c < 0x21u || c > 0x7Eu) return false; return true; }
std::string TrimNull(std::string s) { while (!s.empty() && s.back() == '\0') s.pop_back(); return s; }
bool OptStr(const nlohmann::json& j, const char* k, const std::string& d, std::string& o) { const auto i = j.find(k); return i == j.end() ? (o = d, true) : (i->is_string() && (o = i->get<std::string>(), true)); }
bool OptBool(const nlohmann::json& j, const char* k, bool d, bool& o) noexcept { const auto i = j.find(k); return i == j.end() ? (o = d, true) : (i->is_boolean() && (o = i->get<bool>(), true)); }
bool OptFin(const nlohmann::json& j, const char* k, double d, double& o) noexcept { const auto i = j.find(k); return i == j.end() ? (o = d, true) : (i->is_number() && (o = i->get<double>(), std::isfinite(o))); }
bool OptU64(const nlohmann::json& j, const char* k, uint64_t d, uint64_t lo, uint64_t hi, uint64_t& o) noexcept {
    const auto i = j.find(k); if (i == j.end()) { o = d; return true; } if (!i->is_number_integer()) return false;
    if (i->is_number_unsigned()) { const uint64_t u = i->get<uint64_t>(); return u >= lo && u <= hi && (o = u, true); }
    const int64_t s = i->get<int64_t>(); return s >= 0 && static_cast<uint64_t>(s) >= lo && static_cast<uint64_t>(s) <= hi && (o = static_cast<uint64_t>(s), true);
}
bool OptArr3(const nlohmann::json& j, const char* k, bool& has, std::array<double, 3>& o) noexcept {
    const auto i = j.find(k); if (i == j.end()) { has = false; return true; } if (!i->is_array() || i->size() != 3u) return false;
    for (std::size_t n = 0; n < 3u; ++n) if (!(*i)[n].is_number() || !std::isfinite(o[n] = (*i)[n].get<double>())) return false;
    has = true; return true;
}
bool ParseLane(const std::string& s, exec::VlaExecutionLane& o) noexcept { return (s == "SHADOW_CANARY" && (o = exec::VlaExecutionLane::SHADOW_CANARY, true)) || (s == "ACTIVE_LEAF_SKILL" && (o = exec::VlaExecutionLane::ACTIVE_LEAF_SKILL, true)); }
bool ParseBranch(const std::string& s, exec::VlaControlBranch& o) noexcept { return ((s == "BRANCH_5A" || s == "5A" || s == "BRANCH_5A_CARTESIAN_FDCC_CBF") && (o = exec::VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF, true)) || ((s == "BRANCH_5B" || s == "5B" || s == "BRANCH_5B_JOINT_FDCC_OSCBF") && (o = exec::VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF, true)); }
bool IsAllowedActive(const std::string& t) noexcept {
    return t.compare(0, 4, "GET_") == 0 || t == "PING" || t == "HELLO" || t == "DISARM_VLA_STREAM" || t == "WELD_ARC_STOP" ||
           t == "QUERY_LOGBOOK" || t == "ACKNOWLEDGE_SAFETY_FAULT" || t == "AUTH_SWITCH_USER_ROLE" || t == "STEP_CIA402_DRIVE_STATE" ||
           t == "PROGRAM_CATALOG_LIST" || t == "PROGRAM_SOURCE_GET" || t == "WELD_RECIPE_CATALOG_LIST" || t == "WELD_RECIPE_CATALOG_GET" ||
           t == "WELD_WEAVE_CATALOG_LIST" || t == "WELD_WEAVE_CATALOG_GET";
}
IpcErrorCode MapMotionErr(jobs::MotionStatus s) noexcept {
    if (s == jobs::MotionStatus::OK) return IpcErrorCode::NONE; if (s == jobs::MotionStatus::UNCONFIGURED) return IpcErrorCode::NOT_READY;
    if (s == jobs::MotionStatus::BUSY) return IpcErrorCode::BUSY; if (s == jobs::MotionStatus::MODE_FORBIDDEN || s == jobs::MotionStatus::UNSUPPORTED_MODE) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == jobs::MotionStatus::SAFETY_REJECTED || s == jobs::MotionStatus::FAULT_LATCHED) return IpcErrorCode::FAULT_LATCHED;
    return (s == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::PREFLIGHT_FAILED;
}
}  // namespace

VlaStreamIpcModule::VlaStreamIpcModule(CellSharedContext& ctx) : ctx_(ctx), engine_(std::make_unique<exec::VlaServoStreamEngine>()) {}
VlaStreamIpcModule::~VlaStreamIpcModule() noexcept { StopLanProxy(); if (engine_) { ctx_.runner.DetachVlaStream(engine_.get()); engine_->Disarm(); } }
std::string VlaStreamIpcModule::BoundPullEndpoint() const { std::lock_guard<std::mutex> lk(ep_mtx_); return bound_pull_ep_; }
std::string VlaStreamIpcModule::BoundPubEndpoint() const { std::lock_guard<std::mutex> lk(ep_mtx_); return bound_pub_ep_; }

void VlaStreamIpcModule::LanRxLoop(std::string pull_bind_ep) noexcept {
    zmq::socket_t pull; bool bound = false; std::string ep;
    try {
        pull = zmq::socket_t(*zmq_ctx_, zmq::socket_type::pull);
        pull.set(zmq::sockopt::linger, 0); pull.set(zmq::sockopt::rcvhwm, 16); pull.set(zmq::sockopt::maxmsgsize, kMaxLanPullBytes);
        pull.bind(pull_bind_ep); ep = TrimNull(pull.get(zmq::sockopt::last_endpoint)); bound = !ep.empty();
    } catch (...) { bound = false; }
    { std::lock_guard<std::mutex> lk(ep_mtx_); bound_pull_ep_ = bound ? ep : ""; pull_bind_ok_ = bound; pull_init_done_ = true; }
    pull_cv_.notify_all();
    if (!bound) { try { pull.close(); } catch (...) {} return; }
    VlaChunkPacketV1 pkt{};
    while (!lan_stop_.load(std::memory_order_seq_cst)) {
        if (rx_pause_req_.load(std::memory_order_seq_cst)) {
            rx_paused_.store(true, std::memory_order_seq_cst);
            while (rx_pause_req_.load(std::memory_order_seq_cst) && !lan_stop_.load(std::memory_order_seq_cst)) std::this_thread::yield();
            rx_paused_.store(false, std::memory_order_seq_cst); continue;
        }
        try {
            zmq::pollitem_t item{pull.handle(), 0, ZMQ_POLLIN, 0}; zmq::poll(&item, 1, std::chrono::milliseconds(2));
            if ((item.revents & ZMQ_POLLIN) == 0) continue;
            for (int b = 0; b < 8 && !lan_stop_.load(std::memory_order_acquire) && !rx_pause_req_.load(std::memory_order_acquire); ++b) {
                zmq::message_t msg; if (!pull.recv(msg, zmq::recv_flags::dontwait).has_value()) break;
                if (msg.more()) {
                    zmq::message_t ex; do { if (!pull.recv(ex, zmq::recv_flags::dontwait).has_value()) break; } while (ex.more());
                    malformed_lan_frames_.fetch_add(1ULL, std::memory_order_relaxed); continue;
                }
                if (msg.size() != sizeof(VlaChunkPacketV1)) { malformed_lan_frames_.fetch_add(1ULL, std::memory_order_relaxed); continue; }
                std::memcpy(&pkt, msg.data(), sizeof(pkt)); (void)engine_->WriterGate().TryWriteChunk(pkt);
            }
        } catch (...) { malformed_lan_frames_.fetch_add(1ULL, std::memory_order_relaxed); }
    }
    try { pull.close(); } catch (...) {}
}

bool VlaStreamIpcModule::StartLanProxy(const std::string& pull_bind_ep, const std::string& pub_bind_ep) noexcept {
    if (!ValidEndpoint(pull_bind_ep) || !ValidEndpoint(pub_bind_ep)) return false;
    StopLanProxy(); malformed_lan_frames_.store(0ULL, std::memory_order_release);
    try {
        if (!zmq_ctx_) zmq_ctx_ = std::make_unique<zmq::context_t>(1);
        pub_ = zmq::socket_t(*zmq_ctx_, zmq::socket_type::pub);
        pub_.set(zmq::sockopt::linger, 0); pub_.set(zmq::sockopt::sndhwm, 64); pub_.set(zmq::sockopt::sndtimeo, 0);
        pub_.bind(pub_bind_ep); const std::string actual_pub = TrimNull(pub_.get(zmq::sockopt::last_endpoint));
        if (actual_pub.empty()) { StopLanProxy(); return false; }
        pub_open_ = true;
        { std::lock_guard<std::mutex> lk(ep_mtx_); bound_pub_ep_ = actual_pub; bound_pull_ep_.clear(); pull_init_done_ = pull_bind_ok_ = false; }
        lan_stop_.store(false, std::memory_order_release); rx_pause_req_.store(false, std::memory_order_release); rx_paused_.store(false, std::memory_order_release);
        lan_rx_thread_ = std::thread(&VlaStreamIpcModule::LanRxLoop, this, pull_bind_ep); lan_rx_running_ = true;
        std::unique_lock<std::mutex> lk(ep_mtx_); pull_cv_.wait(lk, [this] { return pull_init_done_; });
        const bool ok = pull_bind_ok_; lk.unlock();
        if (!ok) { StopLanProxy(); return false; } return true;
    } catch (...) { StopLanProxy(); return false; }
}
void VlaStreamIpcModule::PauseLanRx() noexcept { if (!lan_rx_running_) return; rx_pause_req_.store(true, std::memory_order_seq_cst); while (!rx_paused_.load(std::memory_order_seq_cst) && !lan_stop_.load(std::memory_order_seq_cst)) std::this_thread::yield(); }
void VlaStreamIpcModule::ResumeLanRx() noexcept { rx_pause_req_.store(false, std::memory_order_seq_cst); if (!lan_rx_running_) return; while (rx_paused_.load(std::memory_order_seq_cst) && !lan_stop_.load(std::memory_order_seq_cst)) std::this_thread::yield(); }
void VlaStreamIpcModule::StopLanReceiverOnly() noexcept {
    lan_stop_.store(true, std::memory_order_seq_cst); if (lan_rx_thread_.joinable()) lan_rx_thread_.join();
    lan_rx_running_ = false; rx_pause_req_.store(false, std::memory_order_seq_cst); rx_paused_.store(false, std::memory_order_seq_cst); std::lock_guard<std::mutex> lk(ep_mtx_); bound_pull_ep_.clear(); pull_init_done_ = pull_bind_ok_ = false;
}
void VlaStreamIpcModule::StopLanProxy() noexcept {
    StopLanReceiverOnly(); if (pub_open_) { try { pub_.close(); } catch (...) {} pub_open_ = false; }
    { std::lock_guard<std::mutex> lk(ep_mtx_); bound_pub_ep_.clear(); } zmq_ctx_.reset(); last_pub_sim_ns_ = last_pub_epoch_ = 0ULL; last_pub_phase_ = exec::VlaStreamPhase::IDLE;
}

nlohmann::json VlaStreamIpcModule::BuildStatePayload() const {
    const auto t = engine_->Telemetry();
    return {{"lane", exec::ToString(t.lane)}, {"phase", exec::ToString(t.phase)}, {"branch", exec::ToString(t.branch)},
            {"session_epoch", t.session_epoch}, {"last_chunk_id", t.last_chunk_id}, {"effective_expiry_ns", t.effective_expiry_ns},
            {"max_lease_ns", t.max_lease_ns}, {"active_joints", t.active_joints}, {"trusted_authority_cap_pct", t.trusted_authority_cap_pct},
            {"weld_arc_locked_off", t.weld_arc_locked_off}, {"vla_pull_endpoint", BoundPullEndpoint()}, {"vla_pub_endpoint", BoundPubEndpoint()},
            {"accepted_chunks", t.accepted_chunks}, {"dropped_chunks", t.dropped_chunks}, {"pushed_chunks", t.pushed_chunks},
            {"ring_full_drops", t.ring_full_drops}, {"blocked_shadow_writes", t.blocked_shadow_writes}, {"malformed_lan_frames", MalformedLanFrames()},
            {"telemetry_pub_seq", telemetry_pub_seq_}, {"accept_ticks", t.accept_ticks}, {"clamp_ticks", t.clamp_ticks}, {"reject_ticks", t.reject_ticks},
            {"cbf_intervened_ticks", t.cbf_intervened_ticks}, {"cbf_backup_ticks", t.cbf_backup_ticks}, {"rt_rollbacks", t.rt_rollbacks},
            {"last_verdict", t.last_verdict}, {"last_violation_code", t.last_violation_code}, {"last_reject_reason", exec::ToString(t.last_reject_reason)},
            {"last_v2_reason", robotcore::safety::ToString(t.last_v2_reason)}, {"last_stop_reason", t.last_stop_reason[0] ? t.last_stop_reason : "none"},
            {"contact_in_contact", t.contact_in_contact}, {"contact_overload_latched", t.contact_overload_latched},
            {"contact_normal_force_n", t.contact_normal_force_n}, {"tank_energy_j", t.tank_energy_j},
            {"ft_status_flags", t.ft_status_flags}, {"ft_wrench_tcp_n_nm", t.ft_wrench_tcp_n_nm}, {"runner_state", jobs::ToString(ctx_.runner.State())}};
}

bool VlaStreamIpcModule::TryInterceptPre(const IpcEnvelope& req, const std::string&, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {kIpcSchemaV10, "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    auto ok_env = [&](const char* tp, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {kIpcSchemaV10, tp, req.correlation_id, ts_ms, std::move(body)}; return true; };
    try {
        if (!engine_) return false;
        if (req.type == "WELD_ARC_START" && engine_->IsArmed()) return fail(IpcErrorCode::MODE_FORBIDDEN, "vla_stream_weld_arc_locked_off");
        if (!engine_->IsArmedActive()) return false;
        if (req.type == "JOG_STOP" || req.type == "STOP_JOB") {
            StopLanReceiverOnly();
            const auto ms = ctx_.runner.RequestHoldStop(req.type == "JOG_STOP" ? "ipc_jog_stop" : "ipc_stop_job");
            if (ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms));
            const auto t = engine_->Telemetry();
            return (req.type == "JOG_STOP")
                       ? ok_env("JOG_STOP_ACK", {{"runner_state", jobs::ToString(ctx_.runner.State())}, {"vla_phase", exec::ToString(t.phase)}, {"vla_lane", exec::ToString(t.lane)}})
                       : ok_env("JOB_STOPPED", {{"job_id", "vla_stream"}, {"job_state", "STOPPING"}, {"runner_state", jobs::ToString(ctx_.runner.State())}, {"vla_phase", exec::ToString(t.phase)}});
        }
        if (req.type == "STEP_AUT_EXT_PLC_IO") {
            bool usaf = true, me = true, doff = true, ext_st = false;
            return (OptBool(req.payload, "user_saf_closed", true, usaf) && OptBool(req.payload, "move_enable", true, me) &&
                    OptBool(req.payload, "drives_off_n", true, doff) && OptBool(req.payload, "ext_start", false, ext_st) && usaf && me && doff && ext_st)
                       ? fail(IpcErrorCode::BUSY, "vla_stream_active") : false;
        }
        if (req.type == "CONTROL_SUBMIT_STATE") { std::string sa; return (OptStr(req.payload, "action", "", sa) && sa == "step") ? false : fail(IpcErrorCode::BUSY, "vla_stream_active"); }
        return IsAllowedActive(req.type) ? false : fail(IpcErrorCode::BUSY, "vla_stream_active");
    } catch (...) { return fail(IpcErrorCode::INVALID_PAYLOAD, "vla_pre_intercept_error"); }
}

bool VlaStreamIpcModule::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    const auto& t = req.type; if (t != "ARM_VLA_STREAM" && t != "DISARM_VLA_STREAM" && t != "GET_VLA_STREAM_STATE") return false;
    const auto& p = req.payload; const auto& cid = req.correlation_id;
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {kIpcSchemaV10, "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    auto ok_env = [&](const char* tp, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {kIpcSchemaV10, tp, cid, ts_ms, std::move(body)}; return true; };
    try {
        if (t == "GET_VLA_STREAM_STATE") return ok_env("VLA_STREAM_STATE", BuildStatePayload());
        if (t == "DISARM_VLA_STREAM") {
            const auto rs = ctx_.runner.State();
            const bool stop_live = engine_->IsArmedActive() && (rs == jobs::RunnerState::TRAJECTORY_ACTIVE || rs == jobs::RunnerState::STOPPING_HOLD);
            StopLanReceiverOnly();
            if (stop_live) { if (const auto ms = ctx_.runner.RequestHoldStop("ipc_vla_disarm"); ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms)); }
            else { StopLanProxy(); engine_->Disarm(); }
            if (ctx_.logger && ctx_.logger->IsOpen() && ctx_.logger->LogOperatorEvent({0, "vla_stream_disarmed", "", "", "disarm", stop_live ? "stop2" : "idle", cid, -1, 0.0}) != dataplane::LogStatus::OK)
                return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("VLA_STREAM_DISARMED", BuildStatePayload());
        }

        if (!ctx_.runner.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (ctx_.logger == nullptr || !ctx_.logger->IsOpen()) return fail(IpcErrorCode::LOG_ERROR, "session_logger_closed");
        if (ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (engine_->IsArmedActive() || ctx_.runner.State() != jobs::RunnerState::IDLE || IsActiveJob(ctx_.jobs.State()) ||
            ctx_.IsBurstSteppingActive() || (ctx_.Positioner() && ctx_.Positioner()->IsRtcpJobActive())) return fail(IpcErrorCode::BUSY, "cell_or_vla_active");
        if (ctx_.Positioner()) ctx_.Positioner()->SyncPackageCalibrationState(active_model_id);
        if (ctx_.Wave7()) ctx_.Wave7()->SyncPayloadState(active_model_id);
        if (ctx_.Positioner() && ctx_.Positioner()->ZoneCorrupt()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "zone_registry_corrupt");
        if (ctx_.Positioner() && ctx_.Positioner()->HasExtAxes() && ctx_.Positioner()->CalibCorrupt()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "calib_registry_corrupt");
        if (ctx_.Wave7() && ctx_.Wave7()->PayloadCorrupt()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "payload_registry_corrupt");
        if (ctx_.AutonomyMod() && ctx_.AutonomyMod()->IsBeadRejectLatched()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "bead_reject_latched");
        if (ctx_.HasAnyPendingGate(this)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
        const auto osn = ctx_.Orchestrator().Snapshot();
        if (osn.state != exec::OrchestratorState::IDLE || osn.arc_enable_cmd || osn.postflow_gas_active || osn.paused_in_seam) return fail(IpcErrorCode::BUSY, "orchestrator_not_idle_or_arc_active");
        if (ctx_.weld != nullptr) {
            const auto& wc = ctx_.weld->ProcessController();
            if (ctx_.weld->IsWeldFaultLatched() || wc.State() != welding::WeldState::IDLE || wc.LastCommand().arc_enable_cmd || wc.LastFeedback().arc_established)
                return fail(IpcErrorCode::BUSY, "weld_process_not_idle_or_arc_active");
        }
        std::string lane_s, branch_s, pull_ep, pub_ep, cw_preset;
        bool op_conf = false, weld_lock = false, req_crc = true, en_cw = false, has_wp = false, has_wn = false;
        uint64_t cap_pct = 20ULL, lease_ms = 300ULL, silence_ms = 250ULL, obs_age_ms = 250ULL, first_tmo_ms = 1000ULL, cw_delay = 3ULL;
        double wall_off_z_mm = -0.12, brake_scale = 1.05; std::array<double, 3> wp_m{}, wn_v{0.0, 0.0, 1.0};
        if (!OptStr(p, "lane", "SHADOW_CANARY", lane_s) || !OptStr(p, "branch", "BRANCH_5A", branch_s) ||
            !OptBool(p, "operator_confirmed", false, op_conf) || !OptBool(p, "weld_arc_locked_off", false, weld_lock) || !OptBool(p, "require_crc32", true, req_crc) ||
            !OptU64(p, "trusted_authority_cap_pct", 20ULL, 1ULL, 100ULL, cap_pct) || !OptU64(p, "max_lease_ms", 300ULL, 10ULL, 1000ULL, lease_ms) ||
            !OptU64(p, "max_silence_ms", 250ULL, 10ULL, 1000ULL, silence_ms) || !OptU64(p, "max_obs_age_ms", 250ULL, 10ULL, 1000ULL, obs_age_ms) ||
            !OptU64(p, "first_chunk_timeout_ms", 1000ULL, 50ULL, 10000ULL, first_tmo_ms) ||
            !OptStr(p, "pull_bind_endpoint", "tcp://127.0.0.1:0", pull_ep) || !OptStr(p, "pub_bind_endpoint", "tcp://127.0.0.1:0", pub_ep) ||
            !OptBool(p, "enable_contact_wall", false, en_cw) || !OptStr(p, "contact_wall_preset", "HARD_STEEL", cw_preset) ||
            !OptU64(p, "contact_wall_delay_ticks", 3ULL, 0ULL, simulator::ContactWallConfig::kMaxDelayTicks, cw_delay) ||
            !OptFin(p, "wall_offset_z_mm", -0.12, wall_off_z_mm) || !OptFin(p, "braking_margin_scale", 1.05, brake_scale) ||
            !OptArr3(p, "wall_point_m", has_wp, wp_m) || !OptArr3(p, "wall_normal", has_wn, wn_v)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_vla_arm_args");
        exec::VlaStreamConfig cfg{};
        if (!ParseLane(lane_s, cfg.lane) || !ParseBranch(branch_s, cfg.branch) || !req_crc || brake_scale < 1.0 || brake_scale > 5.0 || !ValidEndpoint(pull_ep) || !ValidEndpoint(pub_ep) ||
            std::fabs(wall_off_z_mm) > 1.0e4 || (has_wp && (std::fabs(wp_m[0]) > 1.0e3 || std::fabs(wp_m[1]) > 1.0e3 || std::fabs(wp_m[2]) > 1.0e3)))
            return fail(IpcErrorCode::INVALID_PAYLOAD, !req_crc ? "crc32_required" : "invalid_lane_branch_ep_or_scale");
        if (cap_pct > 20ULL && !weld_lock) return fail(IpcErrorCode::MODE_FORBIDDEN, "authority_over_20pct_requires_weld_arc_locked_off");
        if (cfg.lane == exec::VlaExecutionLane::ACTIVE_LEAF_SKILL) {
            if (ctx_.runner.Mode() != jobs::OperationMode::AUTO) return fail(IpcErrorCode::MODE_FORBIDDEN, "vla_active_requires_auto");
            if (!op_conf) return fail(IpcErrorCode::INVALID_PAYLOAD, "operator_confirmation_required");
            const auto io = ctx_.runner.ReadIoState();
            if (io.estop_active || io.drive_fault_active || io.drive_fault_pin_active || io.drive_fault_latched) return fail(IpcErrorCode::FAULT_LATCHED, "hardware_safety_fault");
            if (!ctx_.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
        }
        const auto& pkg = ctx_.runner.Package(); const auto q11 = ctx_.runner.CurrentAllJointPositions();
        if (!planning::MatchesCertifiedSafetyTcp(ctx_.jobs.ActiveToolSnapshot().tcp_xyz_mm, ctx_.jobs.ActiveToolSnapshot().tcp_rpy_rad, pkg.safety))
            return fail(IpcErrorCode::PREFLIGHT_FAILED, "tool_mismatch");
        IpcErrorCode ge = IpcErrorCode::NONE; std::string gd;
        if (ctx_.Wave7() && !ctx_.Wave7()->PreflightRtcpJobGate(active_model_id, cfg.lane == exec::VlaExecutionLane::SHADOW_CANARY, ge, gd)) return fail(ge, gd);
        cfg.weld_arc_locked_off = weld_lock; cfg.first_chunk_timeout_ns = first_tmo_ms * 1000000ULL; cfg.braking_margin_scale = brake_scale;
        if (ctx_.Wave7()) { cfg.payload_velocity_scale = ctx_.Wave7()->PayloadVelocityScale(); cfg.payload_accel_jerk_scale = ctx_.Wave7()->PayloadAccelJerkScale(); }
        cfg.policy = {pkg.safety.cycle_ns, lease_ms * 1000000ULL, silence_ms * 1000000ULL, obs_age_ms * 1000000ULL, static_cast<uint8_t>(pkg.safety.num_joints), static_cast<uint8_t>(cap_pct), true};
        cfg.enable_contact_wall = en_cw;
        if (en_cw) {
            if (cw_preset == "COMPLIANT_PAD") cfg.contact_wall = simulator::ContactWallConfig::CompliantPad();
            else if (cw_preset == "RIGID_FIXTURE") cfg.contact_wall = simulator::ContactWallConfig::RigidFixture();
            else if (cw_preset == "HARD_STEEL") cfg.contact_wall = simulator::ContactWallConfig::HardSteel();
            else return fail(IpcErrorCode::INVALID_PAYLOAD, "unknown_contact_wall_preset");
            cfg.contact_wall.delay_ticks = static_cast<uint32_t>(cw_delay);
            if (has_wp) cfg.contact_wall.wall_point_m = wp_m;
            else { std::array<double, 3> tx{}, tr{}; if (!planning::ComputeAuthoritativeTcpPose11(pkg, ctx_.jobs.ActiveToolSnapshot(), q11, tx, tr)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "fk_compute_failed"); cfg.contact_wall.wall_point_m = {tx[0] * 1.0e-3, tx[1] * 1.0e-3, (tx[2] + wall_off_z_mm) * 1.0e-3}; }
            if (has_wn) cfg.contact_wall.wall_normal = wn_v;
        }
        const bool keep_proxy = lan_rx_running_ && pub_open_ && !p.contains("pull_bind_endpoint") && !p.contains("pub_bind_endpoint");
        if (!keep_proxy && !StartLanProxy(pull_ep, pub_ep)) { if (!engine_->IsArmedActive()) engine_->Disarm(); return fail(IpcErrorCode::IO_ERROR, "vla_lan_bind_failed"); }
        struct RxPauseGuard { VlaStreamIpcModule* m; explicit RxPauseGuard(VlaStreamIpcModule* x) noexcept : m(x) { if (m) m->PauseLanRx(); } ~RxPauseGuard() noexcept { Release(); } void Release() noexcept { if (m) { m->ResumeLanRx(); m = nullptr; } } } rx_guard(lan_rx_running_ ? this : nullptr);
        const robotcore::safety::WorkspaceZoneSetPod* zptr = (ctx_.Positioner() && ctx_.Positioner()->HasActiveZones()) ? &ctx_.Positioner()->ActiveZones() : nullptr;
        if (!engine_->Arm(pkg, cfg, q11, zptr)) { if (!engine_->IsArmed()) StopLanProxy(); return fail(IpcErrorCode::PREFLIGHT_FAILED, "vla_engine_arm_failed"); }
        if (ctx_.logger->LogOperatorEvent({0, "vla_stream_armed", "", "", lane_s, branch_s, cid, -1, static_cast<double>(cap_pct)}) != dataplane::LogStatus::OK) { engine_->Disarm(); StopLanProxy(); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        if (cfg.lane == exec::VlaExecutionLane::ACTIVE_LEAF_SKILL) if (const auto ms = ctx_.runner.StartVlaStream(*engine_, cid); ms != jobs::MotionStatus::OK) { engine_->Disarm(); StopLanProxy(); return fail(MapMotionErr(ms), jobs::ToString(ms)); }
        rx_guard.Release(); last_pub_sim_ns_ = 0ULL; PublishTelemetryIfArmed(); return ok_env("VLA_STREAM_ARMED", BuildStatePayload());
    } catch (...) { return fail(IpcErrorCode::INVALID_PAYLOAD, "vla_cmd_error"); }
}

void VlaStreamIpcModule::OnPostCommandAccepted(const std::string& req_type) noexcept {
    if (req_type == "SELECT_ROBOT_MODEL" && engine_ && !engine_->IsArmedActive()) { StopLanProxy(); engine_->Disarm(); }
}
void VlaStreamIpcModule::PublishTelemetryIfArmed() noexcept try {
    if (!engine_ || !pub_open_ || !ctx_.runner.IsConfigured()) return;
    const auto t = engine_->Telemetry();
    const bool term_edge = !engine_->IsArmed() && (t.phase == exec::VlaStreamPhase::STANDSTILL || t.phase == exec::VlaStreamPhase::FAULTED) && t.phase != last_pub_phase_;
    if (!engine_->IsArmed() && !term_edge) return;
    const uint64_t sim_ns = ctx_.runner.CurrentTimeNs();
    if (!term_edge && last_pub_sim_ns_ != 0ULL && sim_ns >= last_pub_sim_ns_ && (sim_ns - last_pub_sim_ns_) < 10000000ULL && t.phase == last_pub_phase_ && t.session_epoch == last_pub_epoch_) return;
    const auto& pkg = ctx_.runner.Package(); const auto q11 = ctx_.runner.CurrentAllJointPositions();
    std::array<double, 3> tx{}, tr{}; (void)planning::ComputeAuthoritativeTcpPose11(pkg, ctx_.jobs.ActiveToolSnapshot(), q11, tx, tr);
    const std::string body = nlohmann::json{
        {"schema_version", "vla-obs/0.1"}, {"type", "VLA_OBSERVATION"}, {"seq", ++telemetry_pub_seq_}, {"obs_ts_ns", sim_ns},
        {"session_epoch", t.session_epoch}, {"lane", exec::ToString(t.lane)}, {"phase", exec::ToString(t.phase)}, {"branch", exec::ToString(t.branch)},
        {"active_joints", pkg.safety.num_joints}, {"q11", q11}, {"qd11", ctx_.runner.CurrentAllJointVelocities()}, {"tcp_xyz_mm", tx}, {"tcp_rpy_rad", tr},
        {"ft_wrench_tcp_n_nm", t.ft_wrench_tcp_n_nm}, {"ft_status_flags", t.ft_status_flags}, {"trusted_authority_cap_pct", t.trusted_authority_cap_pct},
        {"max_lease_ns", t.max_lease_ns}, {"cycle_ns", pkg.safety.cycle_ns}, {"weld_arc_locked_off", t.weld_arc_locked_off}}
        .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    (void)pub_.send(zmq::buffer(body), zmq::send_flags::dontwait);
    last_pub_sim_ns_ = sim_ns; last_pub_phase_ = t.phase; last_pub_epoch_ = t.session_epoch;
} catch (...) {}

void VlaStreamIpcModule::AugmentStatusPayload(nlohmann::json& pl) const noexcept try {
    if (!engine_) return; const auto t = engine_->Telemetry();
    pl["vla_stream_lane"] = exec::ToString(t.lane); pl["vla_stream_phase"] = exec::ToString(t.phase);
    pl["vla_weld_arc_locked_off"] = t.weld_arc_locked_off; pl["vla_session_epoch"] = t.session_epoch;
} catch (...) {}
void VlaStreamIpcModule::SafeStopOnShutdown(const char* reason) noexcept try {
    StopLanReceiverOnly(); if (!engine_) return;
    if (engine_->IsArmedActive()) engine_->RequestStop2((reason && reason[0]) ? reason : "daemon_shutdown"); else if (engine_->IsArmed()) engine_->Disarm();
} catch (...) {}
}  // namespace robotcontroller::ipc
