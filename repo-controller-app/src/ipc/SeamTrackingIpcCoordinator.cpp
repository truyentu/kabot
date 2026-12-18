#include "robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace robotcontroller::ipc {
namespace {
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
bool ReqBool(const nlohmann::json& j, const char* k, bool& out) noexcept { const auto it = j.find(k); return it != j.end() && it->is_boolean() && (out = it->get<bool>(), true); }
bool OptBool(const nlohmann::json& j, const char* k, bool def, bool& out) noexcept { return (j.find(k) == j.end()) ? (out = def, true) : ReqBool(j, k, out); }
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) { const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true); }
bool OptStr(const nlohmann::json& j, const char* k, const char* def, std::string& out) { return (j.find(k) == j.end()) ? (out = def, true) : ReqStr(j, k, out); }
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) noexcept { const auto it = j.find(k); return it != j.end() && it->is_number() && (out = it->get<double>(), std::isfinite(out)); }
bool OptFinite(const nlohmann::json& j, const char* k, double def, double& out) noexcept { return (j.find(k) == j.end()) ? (out = def, true) : ReqFinite(j, k, out); }
bool ReqDir3(const nlohmann::json& j, const char* k, std::array<double, 3>& out_unit) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != 3u) return false;
    std::array<double, 3> v{};
    for (std::size_t i = 0; i < 3u; ++i) { if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>()) || std::fabs((*it)[i].get<double>()) > 1.0e5) return false; v[i] = (*it)[i].get<double>(); }
    const double n = std::hypot(v[0], std::hypot(v[1], v[2]));
    return std::isfinite(n) && n > 1.0e-6 && (out_unit = {v[0] / n, v[1] / n, v[2] / n}, true);
}
bool NonCollinear(const std::array<double, 3>& u, const std::array<double, 3>& v) noexcept { return std::fabs(u[0] * v[0] + u[1] * v[1] + u[2] * v[2]) < (1.0 - 1.0e-6); }
const char* SolverStr(const robotcore::config::RobotPackage& pkg, bool cfg) noexcept {
    return (!cfg || !planning::IsArm6Package(pkg)) ? "UNCONFIGURED" : ((robotcore::kinematics::SelectEffectiveIkSolver(pkg.kinematics) == robotcore::kinematics::IKSolverType::ANALYTICAL) ? "ANALYTICAL" : "NUMERICAL");
}
const char* WristStr(const robotcore::config::RobotPackage& pkg, bool cfg) noexcept {
    if (!cfg) return "none";
    return (pkg.kinematics.wrist_type == robotcore::kinematics::WristType::SPHERICAL) ? "spherical" : ((pkg.kinematics.wrist_type == robotcore::kinematics::WristType::OFFSET) ? "offset" : "non_spherical");
}
void ReadDriftPinFile(const std::filesystem::path& sim_pin_dir, double& out_rx, double& out_rz, bool& out_lost) noexcept {
    out_rx = 0.0; out_rz = 0.0; out_lost = false;
    try {
        if (sim_pin_dir.empty()) return;
        std::error_code ec; const auto p = sim_pin_dir / "seam_drift.txt";
        if (!std::filesystem::is_regular_file(p, ec) || ec) return;
        std::ifstream in(p, std::ios::binary); char buf[257]{};
        if (!in.is_open()) return;
        in.read(buf, 256); if (in.gcount() <= 0 || in.gcount() > 256) return;
        std::istringstream iss(std::string(buf, static_cast<std::size_t>(in.gcount()))); std::string tok;
        if (!(iss >> tok)) return;
        if (tok == "LOST" || tok == "lost") { out_lost = true; return; }
        std::size_t idx = 0; const double rx = std::stod(tok, &idx); double rz = 0.0;
        if (idx == tok.size() && (iss >> rz) && std::isfinite(rx) && std::isfinite(rz) && std::fabs(rx) <= 50.0 && std::fabs(rz) <= 50.0) {
            out_rx = rx; out_rz = rz;
        }
    } catch (...) { out_rx = 0.0; out_rz = 0.0; out_lost = false; }
}
}  // namespace

SeamTrackingIpcCoordinator::SeamTrackingIpcCoordinator(
    jobs::MotionSimRunner& runner, jobs::JobManager& jobs, WeldWorkflowCoordinator* weld,
    std::string perception_rep_endpoint, dataplane::SessionEventLogger* logger, uint32_t perception_timeout_ms)
    : runner_(runner), jobs_(jobs), weld_(weld), logger_(logger),
      perception_ep_(std::move(perception_rep_endpoint)), perception_timeout_ms_(std::clamp(perception_timeout_ms, 15u, 35u)) {}

uint64_t SeamTrackingIpcCoordinator::MonotonicNowNs() const noexcept {
    return std::max<uint64_t>(1ULL, (logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
}

nlohmann::json SeamTrackingIpcCoordinator::BuildStatePayload() const {
    const bool cfg = runner_.IsConfigured();
    const auto& pkg = runner_.Package();
    const auto rt_st = runner_.ActiveSeamState();
    const auto& scfg = supervisor_.Config();
    std::array<double, 3> app_mm{0.0, 0.0, 0.0};
    if (cfg && planning::IsArm6Package(pkg) && rt_st.active) {
        const auto& tool = jobs_.ActiveToolSnapshot();
        const auto q_act = runner_.CurrentJointPositions();
        std::array<double, 6> q_nom = q_act;
        for (std::size_t i = 0; i < 6u; ++i) q_nom[i] -= rt_st.active_dq_rad[i];
        const Fk6EvalFn fk_fn = (fk_eval_ != nullptr) ? fk_eval_ : &planning::ComputePackageFk6;
        robotcore::kinematics::FkTransform fk_a{}, fk_n{};
        if (fk_fn(pkg, q_act, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_a) &&
            fk_fn(pkg, q_nom, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_n)) {
            app_mm = {fk_a[3] - fk_n[3], fk_a[7] - fk_n[7], fk_a[11] - fk_n[11]};
        }
    }
    return {{"configured", cfg}, {"allow_seam_offset", cfg && pkg.safety.allow_seam_offset && planning::IsArm6Package(pkg)},
            {"enabled", scfg.enabled}, {"require_arc_on", scfg.require_arc_on},
            {"tracking_state", welding::ToString(supervisor_.State())},
            {"active_ik_solver", SolverStr(pkg, cfg)}, {"active_wrist_type", WristStr(pkg, cfg)},
            {"joint_preset", joint_preset_}, {"perception_online", perception_online_},
            {"lateral_offset_mm", last_prop_.lateral_offset_mm}, {"height_offset_mm", last_prop_.height_offset_mm},
            {"applied_offset_base_mm", app_mm}, {"clamped_envelope", last_dec_.clamped_envelope},
            {"clamped_20pct", rt_st.clamped_20pct}, {"confidence", last_dec_.confidence}, {"lost_frames", last_dec_.lost_frames}};
}

bool SeamTrackingIpcCoordinator::TryInterceptCommand(
    const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    if (req.type != "GET_SEAM_TRACKING_STATE" && req.type != "CONFIGURE_SEAM_TRACKING" && req.type != "RESET_SEAM_TRACKING") return false;
    const auto& p = req.payload; const auto& cid = req.correlation_id;
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    auto ok_env = [&](const char* t, nlohmann::json b) { out_err = IpcErrorCode::NONE; b["ok"] = true; out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(b)}; return true; };
    auto log_op = [&](const char* act, const std::string& rsn) {
        return logger_ == nullptr || !logger_->IsOpen() || logger_->LogOperatorEvent({0, "operator_intervention", "", "", act, rsn, cid, -1, 0.0}) == dataplane::LogStatus::OK;
    };
    if (d7_log_faulted_) return fail(IpcErrorCode::LOG_ERROR, "seam_tracking_log_faulted");
    if (req.type == "GET_SEAM_TRACKING_STATE") return ok_env("SEAM_TRACKING_STATE", BuildStatePayload());

    if (req.type == "RESET_SEAM_TRACKING") {
        runner_.ClearActiveSeamOffset();
        if (supervisor_.State() == welding::SeamTrackSupervisorState::FAULT_ABORTED) {
            auto sc = supervisor_.Config(); sc.enabled = false;
            (void)supervisor_.Configure(sc, runner_.IsConfigured() && runner_.Package().safety.allow_seam_offset && planning::IsArm6Package(runner_.Package()));
        }
        supervisor_.Reset(); last_prop_ = {}; last_dec_ = supervisor_.LastDecision();
        reset_next_poll_ = true; has_anchor_pos_ = false; anchor_locked_ = false; poll_tick_ = 0;
        if (!log_op("reset_seam_tracking", "")) { d7_log_faulted_ = true; return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        return ok_env("SEAM_TRACKING_RESET_ACK", BuildStatePayload());
    }

    if (!runner_.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
    bool enabled = false, req_arc = true; std::string preset;
    double max_lat = 0.0, max_hgt = 0.0, max_rate = 0.0, stale_ms = 0.0;
    std::array<double, 3> tan_u = cfg_tangent_base_, nrm_u = cfg_normal_base_;
    const bool exp_tan = p.contains("seam_tangent_base"), exp_nrm = p.contains("surface_normal_base");
    if (!ReqBool(p, "enabled", enabled) || !OptStr(p, "joint_preset", joint_preset_.c_str(), preset) ||
        (preset != "v_groove" && preset != "lap" && preset != "fillet" && preset != "auto") ||
        !OptFinite(p, "max_lateral_mm", 4.0, max_lat) || max_lat <= 0.0 || max_lat > welding::LiveSeamTrackerSupervisor::kHardMaxOffsetMm ||
        !OptFinite(p, "max_height_mm", 4.0, max_hgt) || max_hgt <= 0.0 || max_hgt > welding::LiveSeamTrackerSupervisor::kHardMaxOffsetMm ||
        !OptFinite(p, "max_step_rate_mm_s", 15.0, max_rate) || max_rate <= 0.0 || max_rate > welding::LiveSeamTrackerSupervisor::kHardMaxStepRateMmS ||
        !OptFinite(p, "max_stale_ms", 150.0, stale_ms) || stale_ms < 10.0 || stale_ms > 500.0 || !OptBool(p, "require_arc_on", true, req_arc) ||
        (exp_tan && !ReqDir3(p, "seam_tangent_base", tan_u)) || (exp_nrm && !ReqDir3(p, "surface_normal_base", nrm_u)) ||
        (exp_tan && exp_nrm && !NonCollinear(tan_u, nrm_u))) {
        return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_seam_tracking_config");
    }
    const auto& pkg = runner_.Package();
    const bool pkg_allows = pkg.safety.allow_seam_offset && planning::IsArm6Package(pkg);
    if (enabled) {
        if (!pkg_allows) return fail(IpcErrorCode::PREFLIGHT_FAILED, "seam_offset_not_allowed_for_package");
        const auto io = runner_.ReadIoState();
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || io.estop_active || io.drive_fault_active || io.drive_fault_pin_active ||
            io.drive_fault_latched || (weld_ != nullptr && weld_->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "fault_latched");
        if (!jobs::AllowsLiveWeldArc(runner_.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "seam_tracking_requires_auto_or_ext_mode");
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "cannot_enable_seam_tracking_while_active");
    }
    welding::SeamTrackSupervisorConfig scfg{enabled, req_arc, max_lat, max_hgt, max_rate, static_cast<uint64_t>(std::llround(stale_ms * 1000000.0))};
    if (!supervisor_.Configure(scfg, pkg_allows)) return fail(IpcErrorCode::INVALID_PAYLOAD, "supervisor_configure_rejected");
    if (!enabled) runner_.ClearActiveSeamOffset();
    joint_preset_ = preset; last_dec_ = supervisor_.LastDecision();
    if (exp_tan) { cfg_tangent_base_ = tan_u; has_explicit_tangent_ = true; } else if (enabled) has_explicit_tangent_ = false;
    if (exp_nrm) { cfg_normal_base_ = nrm_u; has_explicit_normal_ = true; } else if (enabled) has_explicit_normal_ = false;
    reset_next_poll_ = true; has_anchor_pos_ = false; anchor_locked_ = false; poll_tick_ = 0; has_ever_polled_ = false;
    if (!log_op("configure_seam_tracking", enabled ? preset : "disabled")) {
        scfg.enabled = false; (void)supervisor_.Configure(scfg, false); runner_.ClearActiveSeamOffset();
        d7_log_faulted_ = true; return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
    }
    return ok_env("SEAM_TRACKING_CONFIG_ACK", BuildStatePayload());
}

void SeamTrackingIpcCoordinator::OnPostCommandAccepted(const std::string& req_type) noexcept {
    if (req_type == "SELECT_ROBOT_MODEL" || req_type == "SELECT_ACTIVE_TOOL") {
        auto sc = supervisor_.Config(); sc.enabled = false;
        (void)supervisor_.Configure(sc, false); supervisor_.Reset(); runner_.ClearActiveSeamOffset();
        last_prop_ = {}; last_dec_ = supervisor_.LastDecision(); perception_online_ = false; has_ever_polled_ = false;
        has_explicit_tangent_ = false; has_explicit_normal_ = false; has_anchor_pos_ = false; anchor_locked_ = false; reset_next_poll_ = true; poll_tick_ = 0;
    } else if (req_type == "SET_OPERATION_MODE" && !jobs::AllowsLiveWeldArc(runner_.Mode())) {
        auto sc = supervisor_.Config(); sc.enabled = false;
        (void)supervisor_.Configure(sc, runner_.IsConfigured() && runner_.Package().safety.allow_seam_offset && planning::IsArm6Package(runner_.Package()));
        runner_.ClearActiveSeamOffset(); last_dec_ = supervisor_.LastDecision(); reset_next_poll_ = true;
    } else if (req_type == "STOP_JOB" || req_type == "JOG_STOP" || req_type == "PAUSE_JOB" || req_type == "WELD_ARC_STOP" || req_type == "START_HOMING") {
        runner_.ClearActiveSeamOffset();
        if (req_type == "STOP_JOB" || req_type == "JOG_STOP") { supervisor_.Reset(); last_dec_ = supervisor_.LastDecision(); }
        else last_dec_ = supervisor_.Evaluate(std::max(MonotonicNowNs(), last_req_ts_ns_), false, false, cfg_tangent_base_, cfg_normal_base_);
        reset_next_poll_ = true; has_anchor_pos_ = false; anchor_locked_ = false; poll_tick_ = 0;
    }
}

bool SeamTrackingIpcCoordinator::ShouldTrackActiveWeld(bool& out_arc_on) const noexcept {
    out_arc_on = (weld_ != nullptr) && (weld_->ProcessController().LastFeedback().arc_established || weld_->ProcessController().State() == welding::WeldState::ARC_ACTIVE);
    if (!runner_.IsConfigured() || !supervisor_.Config().enabled) return false;
    const auto& pkg = runner_.Package();
    return pkg.safety.allow_seam_offset && planning::IsArm6Package(pkg) && jobs::AllowsLiveWeldArc(runner_.Mode()) && runner_.IsModeMotionPermitted() &&
           runner_.State() == jobs::RunnerState::TRAJECTORY_ACTIVE && (!supervisor_.Config().require_arc_on || out_arc_on);
}

bool SeamTrackingIpcCoordinator::WillPollPerceptionNextCycle() const noexcept {
    bool arc_on = false;
    if (!ShouldTrackActiveWeld(arc_on) || perception_ep_.empty()) return false;
    const uint32_t stride = (!has_ever_polled_ || perception_online_) ? 10u : 200u;
    return (poll_tick_ % stride) == 0u;
}

bool SeamTrackingIpcCoordinator::CallLaserTrackIpc(
    uint64_t req_ts_ns, const std::array<double, 16>& t_bf, double root_x_mm, double root_z_mm,
    bool force_lost_profile, bool reset_tracker, welding::SeamSensorProposalInput& out_prop) {
    out_prop = {};
    if (perception_ep_.empty()) { perception_online_ = false; return false; }
    try {
        const int tmo = static_cast<int>(std::clamp(perception_timeout_ms_, 15u, 35u));
        if (!req_sock_) {
            req_sock_ = std::make_unique<zmq::socket_t>(zmq_ctx_, zmq::socket_type::req);
            req_sock_->set(zmq::sockopt::linger, 0); req_sock_->set(zmq::sockopt::sndtimeo, tmo);
            req_sock_->set(zmq::sockopt::rcvtimeo, tmo); req_sock_->set(zmq::sockopt::maxmsgsize, static_cast<int64_t>(131072));
            req_sock_->connect(perception_ep_);
        }
        const std::string cid = "ltrk-" + std::to_string(req_ts_ns);
        nlohmann::json pl{{"ts_ns", req_ts_ns}, {"root_x_mm", root_x_mm}, {"root_z_mm", root_z_mm}, {"nominal_x_mm", 0.0}, {"nominal_z_mm", 0.0},
                          {"reset_tracker", reset_tracker}, {"joint_preset", joint_preset_}, {"T_base_flange", t_bf}};
        if (force_lost_profile) pl["points_xz_mm"] = nlohmann::json::array();
        const std::string raw = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "LASER_PROFILE_TRACK"}, {"correlation_id", cid}, {"ts_ms", static_cast<int64_t>(req_ts_ns / 1000000ULL)}, {"payload", std::move(pl)}}.dump();
        if (!req_sock_->send(zmq::buffer(raw), zmq::send_flags::none)) { req_sock_.reset(); perception_online_ = false; return false; }
        zmq::message_t rep;
        if (!req_sock_->recv(rep, zmq::recv_flags::none) || rep.more() || rep.size() == 0u || rep.size() > 131072u) { req_sock_.reset(); perception_online_ = false; return false; }
        const uint64_t rx_now = std::max(MonotonicNowNs(), req_ts_ns); last_req_ts_ns_ = rx_now;
        const auto j = nlohmann::json::parse(rep.to_string(), nullptr, false); std::string sv, rcid, rtype, rstat;
        if (!j.is_object() || !ReqStr(j, "schema_version", sv) || sv != "perception-ipc/0.1" || !ReqStr(j, "correlation_id", rcid) || rcid != cid ||
            !ReqStr(j, "type", rtype) || rtype != "LASER_TRACK_PROPOSAL" || !j.contains("payload") || !j["payload"].is_object() ||
            !j["payload"].value("ok", false) || !j["payload"].contains("proposal") || !j["payload"]["proposal"].is_object()) {
            req_sock_.reset(); perception_online_ = false; return false;
        }
        const auto& pr = j["payload"]["proposal"];
        if (!ReqStr(pr, "review_status", rstat) || rstat != "proposal" || !pr.contains("ts_ns") || !pr["ts_ns"].is_number_unsigned() ||
            !ReqBool(pr, "valid", out_prop.valid) || !ReqBool(pr, "tracking_lost", out_prop.tracking_lost) ||
            !ReqFinite(pr, "lateral_offset_mm", out_prop.lateral_offset_mm) || !ReqFinite(pr, "height_offset_mm", out_prop.height_offset_mm) ||
            !ReqFinite(pr, "confidence", out_prop.confidence) || !pr.contains("lost_frames") || !pr["lost_frames"].is_number_unsigned()) {
            req_sock_.reset(); perception_online_ = false; return false;
        }
        const uint64_t pts = pr["ts_ns"].get<uint64_t>(), lfr = pr["lost_frames"].get<uint64_t>();
        if (pts == 0ULL || pts > rx_now || lfr > 0xFFFFFFFFULL || out_prop.confidence < 0.0 || out_prop.confidence > 1.0) {
            req_sock_.reset(); perception_online_ = false; return false;
        }
        out_prop.ts_ns = pts; out_prop.lost_frames = static_cast<uint32_t>(lfr); out_prop.perception_online = true;
        perception_online_ = true; return true;
    } catch (...) { req_sock_.reset(); perception_online_ = false; return false; }
}

dataplane::LogStatus SeamTrackingIpcCoordinator::StepTrackingCycle(
    const std::filesystem::path& sim_pin_dir, bool& out_polled_perception) noexcept {
    out_polled_perception = false;
    try {
        if (d7_log_faulted_) return dataplane::LogStatus::IO_ERROR;
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched())) {
            if (supervisor_.Config().enabled || supervisor_.State() == welding::SeamTrackSupervisorState::TRACKING) {
                supervisor_.LatchFaultAbort(); last_dec_ = supervisor_.LastDecision(); runner_.ClearActiveSeamOffset();
            }
            return dataplane::LogStatus::OK;
        }
        if (!supervisor_.Config().enabled) { runner_.ClearActiveSeamOffset(); return dataplane::LogStatus::OK; }
        bool arc_on = false;
        if (!ShouldTrackActiveWeld(arc_on)) {
            poll_tick_ = 0; has_anchor_pos_ = false; anchor_locked_ = false; reset_next_poll_ = true;
            last_dec_ = supervisor_.Evaluate(std::max(MonotonicNowNs(), last_req_ts_ns_), false, arc_on, cfg_tangent_base_, cfg_normal_base_);
            runner_.ClearActiveSeamOffset(); return dataplane::LogStatus::OK;
        }

        const auto& pkg = runner_.Package(); const auto& act_tool = jobs_.ActiveToolSnapshot();
        const auto q_cur = runner_.CurrentJointPositions(); const auto rt_st = runner_.ActiveSeamState();
        std::array<double, 6> q_nom = q_cur;
        if (rt_st.active) for (std::size_t i = 0; i < 6u; ++i) q_nom[i] -= rt_st.active_dq_rad[i];
        const Fk6EvalFn fk_fn = (fk_eval_ != nullptr) ? fk_eval_ : &planning::ComputePackageFk6;
        robotcore::kinematics::FkTransform t_bf{}, t_tcp{};
        const bool bf_ok = fk_fn(pkg, q_nom, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, t_bf);
        const bool tcp_ok = has_explicit_tangent_ || fk_fn(pkg, q_nom, act_tool.tcp_xyz_mm, act_tool.tcp_rpy_rad, t_tcp);
        if (!bf_ok || !tcp_ok) {
            const uint64_t fail_ns = std::max(MonotonicNowNs(), last_req_ts_ns_);
            last_prop_ = {fail_ns, 0.0, 0.0, 0.0, 0u, false, true, true};
            supervisor_.IngestProposal(last_prop_);
            last_dec_ = supervisor_.Evaluate(fail_ns, true, arc_on, cfg_tangent_base_, cfg_normal_base_);
            reset_next_poll_ = true; has_anchor_pos_ = false; anchor_locked_ = false;
            runner_.ClearActiveSeamOffset();
            return dataplane::LogStatus::OK;
        }
        if (!has_explicit_tangent_) {
            const std::array<double, 3> p_nom{t_tcp[3], t_tcp[7], t_tcp[11]};
            if (!has_anchor_pos_) { anchor_nom_pos_ = p_nom; has_anchor_pos_ = true; }
            else {
                const std::array<double, 3> dp{p_nom[0] - anchor_nom_pos_[0], p_nom[1] - anchor_nom_pos_[1], p_nom[2] - anchor_nom_pos_[2]};
                const double dist = std::hypot(dp[0], std::hypot(dp[1], dp[2]));
                if (dist >= (anchor_locked_ ? 2.0 : 0.05)) { auto_tangent_base_ = {dp[0] / dist, dp[1] / dist, dp[2] / dist}; anchor_nom_pos_ = p_nom; anchor_locked_ = true; }
            }
        }

        const uint32_t stride = (!has_ever_polled_ || perception_online_) ? 10u : 200u;
        if ((poll_tick_++ % stride) == 0u) {
            has_ever_polled_ = true;
            if (perception_ep_.empty()) {
                perception_online_ = false; last_prop_ = {MonotonicNowNs(), 0.0, 0.0, 0.0, 0u, false, true, false}; supervisor_.IngestProposal(last_prop_);
            } else {
                double rx = 0.0, rz = 0.0; bool force_lost = false; ReadDriftPinFile(sim_pin_dir, rx, rz, force_lost);
                const uint64_t req_ts = std::max(MonotonicNowNs(), last_req_ts_ns_ + 1000ULL); last_req_ts_ns_ = req_ts;
                welding::SeamSensorProposalInput prop{}; const bool do_rst = reset_next_poll_; reset_next_poll_ = false;
                out_polled_perception = true;
                if (CallLaserTrackIpc(req_ts, t_bf, rx, rz, force_lost, do_rst, prop)) { last_prop_ = prop; supervisor_.IngestProposal(prop); }
                else { last_prop_ = {MonotonicNowNs(), 0.0, 0.0, 0.0, 0u, false, true, false}; supervisor_.IngestProposal(last_prop_); reset_next_poll_ = true; poll_tick_ = 1u; }
            }
        }

        const auto& tan_b = has_explicit_tangent_ ? cfg_tangent_base_ : auto_tangent_base_;
        std::array<double, 3> nrm_b = cfg_normal_base_;
        if (!has_explicit_normal_) {
            const std::array<double, 3> wn{-pkg.safety.work_normal[0], -pkg.safety.work_normal[1], -pkg.safety.work_normal[2]};
            const double wn_len = std::hypot(wn[0], std::hypot(wn[1], wn[2]));
            nrm_b = (wn_len > 1.0e-6) ? std::array<double, 3>{wn[0] / wn_len, wn[1] / wn_len, wn[2] / wn_len} : std::array<double, 3>{0.0, 0.0, 1.0};
            if (!NonCollinear(tan_b, nrm_b)) nrm_b = NonCollinear(tan_b, {0.0, 1.0, 0.0}) ? std::array<double, 3>{0.0, 1.0, 0.0} : std::array<double, 3>{1.0, 0.0, 0.0};
        }
        const uint64_t eval_ns = std::max(MonotonicNowNs(), last_req_ts_ns_);
        last_dec_ = supervisor_.Evaluate(eval_ns, true, arc_on, tan_b, nrm_b);
        (void)runner_.SetActiveSeamOffset(last_dec_.apply_rt_offset, last_dec_.base_offset_mm_rad);
        return dataplane::LogStatus::OK;
    } catch (...) { runner_.ClearActiveSeamOffset(); return dataplane::LogStatus::IO_ERROR; }
}

void SeamTrackingIpcCoordinator::SafeStopOnShutdown() noexcept {
    req_sock_.reset(); auto sc = supervisor_.Config(); sc.enabled = false;
    (void)supervisor_.Configure(sc, false); supervisor_.Reset();
    last_dec_ = supervisor_.LastDecision(); runner_.ClearActiveSeamOffset();
}

}  // namespace robotcontroller::ipc
