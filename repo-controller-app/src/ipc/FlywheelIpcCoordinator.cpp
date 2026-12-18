#include "robotcontroller/ipc/FlywheelIpcCoordinator.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace robotcontroller::ipc {
namespace {

bool IsActiveJob(jobs::JobState s) noexcept {
    return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING ||
           s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING;
}

bool ReqNonEmptyStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_string()) return false;
    out = it->get<std::string>();
    return !out.empty() && out.size() <= 128u;
}

bool OptFinite(const nlohmann::json& j, const char* k, double def, double& out) {
    const auto it = j.find(k);
    if (it == j.end()) { out = def; return true; }
    if (!it->is_number()) return false;
    const double v = it->get<double>();
    return std::isfinite(v) && (out = v, true);
}

bool IsValidSha256(const std::string& s) noexcept {
    if (s.size() != 64u) return false;
    for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}

}  // namespace

FlywheelIpcCoordinator::FlywheelIpcCoordinator(
    jobs::MotionSimRunner& runner, jobs::JobManager& jobs, WeldWorkflowCoordinator* weld,
    ScanToWeldCoordinator* scan, dataplane::SessionEventLogger* logger,
    dataplane::JointStateLogger* d1_logger, std::string session_id,
    std::string perception_rep_endpoint, uint32_t perception_timeout_ms)
    : runner_(runner),
      jobs_(jobs),
      weld_(weld),
      scan_(scan),
      logger_(logger),
      d1_logger_(d1_logger),
      session_id_(std::move(session_id)),
      perception_ep_(std::move(perception_rep_endpoint)),
      perception_timeout_ms_(std::clamp<uint32_t>(perception_timeout_ms, 20u, 450u)) {}

bool FlywheelIpcCoordinator::CallPerceptionRpc(const std::string& type, const std::string& cid,
                                               int64_t ts_ms, const nlohmann::json& payload,
                                               nlohmann::json& out_reply) {
    out_reply = nlohmann::json::object();
    if (perception_ep_.empty()) { perception_online_ = false; return false; }
    try {
        const int tmo = static_cast<int>(std::clamp<uint32_t>(perception_timeout_ms_, 20u, 450u));
        const auto t_start = std::chrono::steady_clock::now();
        zmq::socket_t req(zmq_ctx_, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::sndtimeo, tmo);
        req.set(zmq::sockopt::rcvtimeo, tmo);
        req.set(zmq::sockopt::maxmsgsize, static_cast<int64_t>(262144));
        req.connect(perception_ep_);
        const std::string raw = nlohmann::json{
            {"schema_version", "perception-ipc/0.1"}, {"type", type},
            {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", payload}}
            .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        if (!req.send(zmq::buffer(raw), zmq::send_flags::none)) { perception_online_ = false; return false; }
        // Single wall-clock budget <= 450ms across send + recv (F068 < 500ms)
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t_start).count();
        const int rem_ms = tmo - static_cast<int>(std::max<int64_t>(0, elapsed_ms));
        if (rem_ms <= 0) { perception_online_ = false; return false; }
        req.set(zmq::sockopt::rcvtimeo, rem_ms);
        zmq::message_t rep;
        if (!req.recv(rep, zmq::recv_flags::none) || rep.more() || rep.size() == 0u || rep.size() > 262144u) {
            bool more = rep.more();
            while (more) { zmq::message_t drop; if (!req.recv(drop, zmq::recv_flags::dontwait)) break; more = drop.more(); }
            perception_online_ = false;
            return false;
        }
        auto j = nlohmann::json::parse(rep.to_string(), nullptr, false);
        std::string sv, rcid, rtype;
        if (j.is_discarded() || !j.is_object() || !ReqNonEmptyStr(j, "schema_version", sv) || sv != "perception-ipc/0.1" ||
            !ReqNonEmptyStr(j, "correlation_id", rcid) || rcid != cid || !ReqNonEmptyStr(j, "type", rtype) ||
            !j.contains("payload") || !j["payload"].is_object()) {
            perception_online_ = false;
            return false;
        }
        perception_online_ = true;
        out_reply = std::move(j);
        return true;
    } catch (...) {
        perception_online_ = false;
        return false;
    }
}

bool FlywheelIpcCoordinator::UpdateRegistryCache(const nlohmann::json& pl) {
    if (!pl.is_object() || (pl.contains("ok") && (!pl["ok"].is_boolean() || !pl["ok"].get<bool>())) ||
        !pl.contains("active") || !pl["active"].is_object() ||
        !pl.contains("has_canary") || !pl["has_canary"].is_boolean() ||
        !pl.contains("has_previous") || !pl["has_previous"].is_boolean() ||
        !pl.contains("revision") || !pl["revision"].is_number_integer()) return false;
    const auto& rev_it = pl["revision"];
    uint64_t rev = 0;
    if (rev_it.is_number_unsigned()) rev = rev_it.get<uint64_t>();
    else {
        const int64_t rv = rev_it.get<int64_t>();
        if (rv < 0) return false;
        rev = static_cast<uint64_t>(rv);
    }
    const auto& act = pl["active"];
    std::string aid, aver, asha;
    if (!ReqNonEmptyStr(act, "model_id", aid) || !ReqNonEmptyStr(act, "model_version", aver) ||
        !ReqNonEmptyStr(act, "manifest_sha256", asha) || !IsValidSha256(asha)) return false;
    const bool hc = pl["has_canary"].get<bool>(), hp = pl["has_previous"].get<bool>();
    std::string cid_s, cver, csha, pid_s, pver, psha;
    if (hc) {
        if (!pl.contains("canary") || !pl["canary"].is_object() ||
            !ReqNonEmptyStr(pl["canary"], "model_id", cid_s) || !ReqNonEmptyStr(pl["canary"], "model_version", cver) ||
            !ReqNonEmptyStr(pl["canary"], "manifest_sha256", csha) || !IsValidSha256(csha)) return false;
    }
    if (hp) {
        if (!pl.contains("previous") || !pl["previous"].is_object() ||
            !ReqNonEmptyStr(pl["previous"], "model_id", pid_s) || !ReqNonEmptyStr(pl["previous"], "model_version", pver) ||
            !ReqNonEmptyStr(pl["previous"], "manifest_sha256", psha) || !IsValidSha256(psha)) return false;
    }
    registry_revision_ = rev;
    active_model_id_ = std::move(aid);
    active_model_version_ = std::move(aver);
    active_model_sha256_ = std::move(asha);
    has_canary_ = hc;
    canary_model_version_ = std::move(cver);
    has_previous_ = hp;
    if (pl.contains("shadow_canary_enabled") && pl["shadow_canary_enabled"].is_boolean()) shadow_enabled_ = pl["shadow_canary_enabled"].get<bool>();
    else if (pl.contains("shadow_enabled") && pl["shadow_enabled"].is_boolean()) shadow_enabled_ = pl["shadow_enabled"].get<bool>();
    if (pl.contains("shadow_budget_ms") && pl["shadow_budget_ms"].is_number_unsigned()) shadow_budget_ms_ = static_cast<uint32_t>(std::clamp<uint64_t>(pl["shadow_budget_ms"].get<uint64_t>(), 10ULL, 450ULL));
    if (pl.contains("shadow_completed_count") && pl["shadow_completed_count"].is_number_unsigned()) shadow_completed_ = pl["shadow_completed_count"].get<uint64_t>();
    else if (pl.contains("shadow_completed") && pl["shadow_completed"].is_number_unsigned()) shadow_completed_ = pl["shadow_completed"].get<uint64_t>();
    if (pl.contains("shadow_failure_count") && pl["shadow_failure_count"].is_number_unsigned()) shadow_faults_ = pl["shadow_failure_count"].get<uint64_t>();
    else if (pl.contains("shadow_faults") && pl["shadow_faults"].is_number_unsigned()) shadow_faults_ = pl["shadow_faults"].get<uint64_t>();
    registry_synced_ = true;
    return true;
}

bool FlywheelIpcCoordinator::EnsureRegistrySynced(const std::string& cid, int64_t ts_ms) {
    if (perception_ep_.empty()) { perception_online_ = false; return false; }
    nlohmann::json rep;
    if (!CallPerceptionRpc("GET_MODEL_REGISTRY", cid, ts_ms, nlohmann::json::object(), rep)) return false;
    if (rep.value("type", "") != "MODEL_REGISTRY" || !UpdateRegistryCache(rep["payload"])) { registry_synced_ = false; return false; }
    return true;
}

bool FlywheelIpcCoordinator::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id,
                                                 int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        const bool is_dp = (req.type == "GET_DATAPLANE_STATE");
        const bool is_reg = (req.type == "GET_MODEL_REGISTRY");
        const bool is_reg_can = (req.type == "REGISTER_CANARY_MODEL");
        const bool is_shadow = (req.type == "SET_CANARY_SHADOW_MODE");
        const bool is_prom = (req.type == "PROMOTE_CANARY_MODEL");
        const bool is_rb = (req.type == "ROLLBACK_MODEL");
        if (!is_dp && !is_reg && !is_reg_can && !is_shadow && !is_prom && !is_rb) return false;

        const auto& p = req.payload;
        const auto& cid = req.correlation_id;
        auto fail = [&](IpcErrorCode c, const std::string& d) {
            out_err = c;
            out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}};
            return true;
        };
        auto ok_env = [&](const char* t, nlohmann::json body) {
            out_err = IpcErrorCode::NONE;
            body["ok"] = true;
            out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(body)};
            return true;
        };
        auto invalidate_scan = [&]() {
            if (scan_ != nullptr) {
                scan_->OnPostCommandAccepted("SET_WELD_RECIPE");
                scan_->OnPostCommandAccepted("LOAD_JOB");
            }
        };

        if (is_dp) {
            dataplane::DataPlaneHealthSnapshot hp{};
            const bool sess_open = (logger_ != nullptr && logger_->IsOpen());
            if (d1_logger_ != nullptr && sess_open) hp = d1_logger_->RefreshDiskHealth();
            else { hp.disk_alert = "UNKNOWN"; hp.safety_logging_protected = false; }
            dataplane::SessionSummary sum{};
            if (logger_ != nullptr) sum = logger_->CurrentSummary();
            return ok_env("DATAPLANE_STATE", {
                {"configured", runner_.IsConfigured()}, {"session_open", sess_open},
                {"session_id", sess_open ? session_id_ : ""},
                {"d1_records_written", hp.d1_records_written}, {"dropped_d1_records", hp.dropped_d1_records},
                {"d1_records_decimated", hp.d1_records_decimated}, {"last_d1_ts_ns", hp.last_d1_ts_ns},
                {"operator_events", sum.operator_events}, {"ui_events", sum.ui_events},
                {"safety_events", sum.safety_events}, {"interventions", sum.interventions},
                {"disk_probe_valid", hp.disk_probe_valid}, {"disk_usage_pct", hp.disk_usage_pct},
                {"disk_warning_active", hp.disk_warning_active}, {"d1_shedding_active", hp.d1_shedding_active},
                {"disk_alert", hp.disk_alert}, {"safety_logging_protected", hp.safety_logging_protected},
                {"perception_configured", !perception_ep_.empty()}, {"perception_online", perception_online_},
                {"registry_synced", registry_synced_}, {"registry_revision", registry_revision_},
                {"active_model_id", active_model_id_}, {"active_model_version", active_model_version_},
                {"active_model_sha256", active_model_sha256_}, {"has_canary_model", has_canary_},
                {"canary_model_version", canary_model_version_}, {"has_previous_model", has_previous_},
                {"canary_shadow_enabled", shadow_enabled_}, {"canary_shadow_budget_ms", shadow_budget_ms_},
                {"canary_shadow_completed", shadow_completed_}, {"canary_shadow_faults", shadow_faults_}});
        }

        if (is_reg) {
            if (perception_ep_.empty()) { perception_online_ = false; return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured"); }
            nlohmann::json rep;
            if (!CallPerceptionRpc("GET_MODEL_REGISTRY", cid, ts_ms, nlohmann::json::object(), rep)) {
                return fail(IpcErrorCode::IO_ERROR, "perception_unavailable");
            }
            if (rep["type"].get<std::string>() != "MODEL_REGISTRY" || !UpdateRegistryCache(rep["payload"])) {
                registry_synced_ = false;
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_model_registry_reply");
            }
            return ok_env("MODEL_REGISTRY", rep["payload"]);
        }

        if (is_shadow) {
            const auto en_it = p.find("enabled");
            if (en_it == p.end() || !en_it->is_boolean()) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_shadow_enabled_bool");
            uint32_t bms = shadow_budget_ms_;
            if (p.contains("budget_ms")) {
                if (!p["budget_ms"].is_number_integer()) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_shadow_budget_ms");
                uint64_t bv = 0;
                if (p["budget_ms"].is_number_unsigned()) bv = p["budget_ms"].get<uint64_t>();
                else {
                    const int64_t sv = p["budget_ms"].get<int64_t>();
                    if (sv < 0) return fail(IpcErrorCode::INVALID_PAYLOAD, "shadow_budget_ms_out_of_range_10_450");
                    bv = static_cast<uint64_t>(sv);
                }
                if (bv < 10ULL || bv > 450ULL) return fail(IpcErrorCode::INVALID_PAYLOAD, "shadow_budget_ms_out_of_range_10_450");
                bms = static_cast<uint32_t>(bv);
            }
            if (perception_ep_.empty()) { perception_online_ = false; return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured"); }
            nlohmann::json rep;
            if (!CallPerceptionRpc("SET_CANARY_SHADOW_MODE", cid, ts_ms, {{"enabled", en_it->get<bool>()}, {"budget_ms", bms}}, rep))
                return fail(IpcErrorCode::IO_ERROR, "perception_unavailable");
            if (rep.value("type", "") != "CANARY_SHADOW_MODE_UPDATED") {
                std::string rc;
                return fail(IpcErrorCode::PREFLIGHT_FAILED, ReqNonEmptyStr(rep["payload"], "error_code", rc) ? rc : "shadow_mode_rejected");
            }
            auto out_pl = rep["payload"];
            if (out_pl.contains("shadow_canary_enabled")) {
                if (!out_pl["shadow_canary_enabled"].is_boolean()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_shadow_mode_reply");
                shadow_enabled_ = out_pl["shadow_canary_enabled"].get<bool>();
            } else if (out_pl.contains("enabled")) {
                if (!out_pl["enabled"].is_boolean()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_shadow_mode_reply");
                shadow_enabled_ = out_pl["enabled"].get<bool>();
            } else {
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_shadow_mode_reply");
            }
            if (out_pl.contains("budget_ms")) {
                if (!out_pl["budget_ms"].is_number_unsigned()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_shadow_mode_reply");
                const uint64_t rb = out_pl["budget_ms"].get<uint64_t>();
                if (rb < 10ULL || rb > 450ULL) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_shadow_mode_reply");
                shadow_budget_ms_ = static_cast<uint32_t>(rb);
            } else {
                shadow_budget_ms_ = bms;
            }
            out_pl["enabled"] = shadow_enabled_;
            out_pl["shadow_canary_enabled"] = shadow_enabled_;
            if (logger_ != nullptr && logger_->IsOpen() &&
                logger_->LogOperatorEvent({0, "canary_shadow_mode_updated", "", "", shadow_enabled_ ? "enable_shadow" : "disable_shadow",
                                           "budget_ms=" + std::to_string(shadow_budget_ms_), cid, -1, 0.0}) != dataplane::LogStatus::OK) {
                return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            }
            return ok_env("CANARY_SHADOW_MODE_UPDATED", std::move(out_pl));
        }

        // R3 Safety Gates for REGISTER_CANARY_MODEL, PROMOTE_CANARY_MODEL and ROLLBACK_MODEL
        const auto oc_it = p.find("operator_confirmed");
        if (oc_it == p.end() || !oc_it->is_boolean() || !oc_it->get<bool>()) {
            return fail(IpcErrorCode::INVALID_PAYLOAD, "operator_confirmation_required");
        }
        double max_rms = 0.5, max_int = 0.20, can_rms = 0.0, can_int = 0.0;
        std::string can_mid, can_ver, can_sha, can_vsha;
        bool can_sreg = false;
        nlohmann::json can_params = {
            {"inlier_threshold_mm", 0.5}, {"min_dihedral_deg", 60.0}, {"min_seam_length_mm", 5.0},
            {"min_plane_inliers", 12}, {"ransac_iterations", 120}, {"rng_seed", 42}};
        if (is_reg_can) {
            if (!ReqNonEmptyStr(p, "model_id", can_mid) || !ReqNonEmptyStr(p, "model_version", can_ver) ||
                can_ver.find('|') != std::string::npos ||
                !ReqNonEmptyStr(p, "manifest_sha256", can_sha) || !IsValidSha256(can_sha) ||
                !ReqNonEmptyStr(p, "validation_report_sha256", can_vsha) || !IsValidSha256(can_vsha) ||
                !p.contains("safety_regression_passed") || !p["safety_regression_passed"].is_boolean() ||
                !OptFinite(p, "holdout_rms_mm", 0.2, can_rms) || can_rms < 0.0 || can_rms > 2.0 ||
                !OptFinite(p, "holdout_intervention_rate", 0.05, can_int) || can_int < 0.0 || can_int > 1.0)
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_canary_model_payload");
            can_sreg = p["safety_regression_passed"].get<bool>();
            if (p.contains("params")) {
                if (!p["params"].is_object()) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_canary_params");
                can_params = p["params"];
            }
        }
        if (is_prom) {
            if (!OptFinite(p, "max_holdout_rms_mm", 0.5, max_rms) || max_rms <= 0.0 || max_rms > 2.0 ||
                !OptFinite(p, "max_intervention_rate", 0.20, max_int) || max_int < 0.0 || max_int > 1.0) {
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_promote_thresholds");
            }
        }
        if (!runner_.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (runner_.State() == jobs::RunnerState::IDLE) {
            if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) {
                SyncFaultLatchToJobs(runner_, jobs_);
                return fail((hw == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::FAULT_LATCHED, jobs::ToString(hw));
            }
        }
        const auto io = runner_.ReadIoState();
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched()) ||
            io.estop_active || io.drive_fault_active || io.drive_fault_pin_active || io.drive_fault_latched) {
            return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        }
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State()) ||
            (weld_ != nullptr && weld_->ProcessController().State() != welding::WeldState::IDLE) ||
            (cell_busy_cb_ && cell_busy_cb_())) {
            return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        }
        if (perception_ep_.empty()) { perception_online_ = false; return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured"); }
        // Fail-closed D7 audit requirement: refuse mutating model rollout if session logger is absent or closed
        if (logger_ == nullptr || !logger_->IsOpen()) return fail(IpcErrorCode::LOG_ERROR, "session_logger_closed");

        nlohmann::json rpc_pl = nlohmann::json::object();
        if (is_reg_can) {
            rpc_pl = {{"model_id", can_mid}, {"model_version", can_ver}, {"manifest_sha256", can_sha},
                      {"validation_report_sha256", can_vsha}, {"safety_regression_passed", can_sreg},
                      {"holdout_rms_mm", can_rms}, {"holdout_intervention_rate", can_int}, {"params", std::move(can_params)}};
        }
        if (is_prom) { rpc_pl["max_holdout_rms_mm"] = max_rms; rpc_pl["max_intervention_rate"] = max_int; }
        nlohmann::json rep;
        if (!CallPerceptionRpc(req.type, cid, ts_ms, rpc_pl, rep)) {
            // Mutating RPC outcome is ambiguous (perception may have committed before timeout/disconnect): fail-closed!
            registry_synced_ = false;
            invalidate_scan();
            return fail(IpcErrorCode::IO_ERROR, "perception_unavailable");
        }
        const std::string exp_type = is_reg_can ? "CANARY_MODEL_REGISTERED" : (is_prom ? "MODEL_PROMOTED" : "MODEL_ROLLED_BACK");
        if (rep["type"].get<std::string>() != exp_type) {
            std::string det = "model_rollout_rejected";
            std::string rc;
            if (ReqNonEmptyStr(rep["payload"], "error_code", rc)) det = std::move(rc);
            return fail(IpcErrorCode::PREFLIGHT_FAILED, det);
        }
        // Model state changed on perception: invalidate pending & accepted scan proposals immediately!
        if (!is_reg_can) invalidate_scan();
        if (!UpdateRegistryCache(rep["payload"])) {
            registry_synced_ = false;
            return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_model_rollout_reply");
        }
        const char* ev_name = is_reg_can ? "model_canary_registered" : (is_prom ? "model_canary_promoted" : "model_rolled_back");
        const char* act_name = is_reg_can ? "register_canary" : (is_prom ? "promote_canary" : "rollback_model");
        const std::string reason_tag = is_reg_can ? (can_mid + "@" + can_ver) : (active_model_id_ + "@" + active_model_version_);
        if (logger_->LogOperatorEvent({0, ev_name, "", "", act_name, reason_tag, cid, -1, 0.0}) != dataplane::LogStatus::OK) {
            return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        }
        return ok_env(exp_type.c_str(), rep["payload"]);
    } catch (...) {
        out_err = IpcErrorCode::INVALID_PAYLOAD;
        out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms,
                    {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "flywheel_coordinator_exception"}}};
        return true;
    }
}

}  // namespace robotcontroller::ipc
